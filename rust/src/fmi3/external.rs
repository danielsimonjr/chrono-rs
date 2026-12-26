//! `ChExternalFmu` of Chrono::FMI: a model-exchange FMU (FMI 2.0 or 3.0) wrapped as the
//! ODE item `ChExternalDynamicsODE`, whose states the Chrono system integrates.
//!
//! In the crate and in the browser an FMU is a Rust trait object ([ModelExchange]), never a
//! native library: [Component] of any [Model] (for example the Van der Pol units of
//! [super::vdp]) is one. [ExternalFmu] holds the setters of the C++ class with the checks of
//! `ChFmu2Wrapper` and `ChFmu3Wrapper`, the inputs evaluated at each update, and the step of
//! a `ChSystemSMC` that holds only this item: the Euler implicit linearized integrator with
//! the unit mass of `ChVariablesGenericDiagonalMass` and a non-stiff item, which is the
//! explicit Euler step `y += h f(t, y)` with `f` computed at the end of the previous step.
use super::{
    Causality, Description, Family, FamilyKind, Initial, Type, Value, Variability, Version,
};
use crate::fmi2::units::{Component, Model};
use crate::functions::ScalarFunction;
use std::collections::BTreeSet;
use std::fmt::Write;

/// `ChFmuWrapper`: the importer calls of one model-exchange FMU, by variable name.
pub trait ModelExchange {
    /// The model description (variables, model structure).
    fn description(&self) -> &Description;
    fn get(&self, name: &str) -> Option<Value>;
    /// `None` refuses the value (unknown variable, access rule) and leaves the FMU unchanged.
    fn set(&mut self, name: &str, value: Value) -> Option<()>;
    fn enter_initialization_mode(&mut self) -> Option<()>;
    fn exit_initialization_mode(&mut self) -> Option<()>;
    fn set_time(&mut self, time: f64) -> Option<()>;
    fn continuous_states(&self) -> Vec<f64>;
    fn set_continuous_states(&mut self, x: &[f64]) -> Option<()>;
    /// `GetDerivatives`, with the pre- and post-step callbacks of the unit.
    fn derivatives(&mut self) -> Option<Vec<f64>>;
    /// `SetDebugLogging`: the unit writes its messages of `categories`. A unit without messages has
    /// nothing to change.
    fn set_debug_logging(&mut self, _on: bool, _categories: &[String]) -> Option<()> {
        Some(())
    }
}

impl<M: Model> ModelExchange for Component<M> {
    fn description(&self) -> &Description {
        Component::description(self)
    }
    fn get(&self, name: &str) -> Option<Value> {
        let (ty, reference) = self.reference(name)?;
        Component::get(self, ty, reference)
    }
    fn set(&mut self, name: &str, value: Value) -> Option<()> {
        let (ty, reference) = self.reference(name)?;
        Component::set(self, ty, reference, value)
    }
    fn enter_initialization_mode(&mut self) -> Option<()> {
        Component::enter_initialization_mode(self)
    }
    fn exit_initialization_mode(&mut self) -> Option<()> {
        Component::exit_initialization_mode(self)
    }
    fn set_time(&mut self, time: f64) -> Option<()> {
        Component::set_time(self, time)
    }
    fn continuous_states(&self) -> Vec<f64> {
        Component::continuous_states(self)
    }
    fn set_continuous_states(&mut self, x: &[f64]) -> Option<()> {
        Component::set_continuous_states(self, x)
    }
    fn derivatives(&mut self) -> Option<Vec<f64>> {
        Component::derivatives(self)
    }
}

/// The setter a name is checked for: `checkState`, `checkInput`, `checkParamReal`,
/// `checkParamInt`, `checkParamString`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Check {
    State,
    Input,
    Real,
    Int,
    String,
}

/// A continuous input: a `std::function` (`SetRealInputFunction`) or a `ChFunction`
/// (`SetRealInputChFunction`).
pub enum Input {
    Function(Box<dyn Fn(f64) -> f64>),
    ChFunction(Box<dyn ScalarFunction>),
}

impl Input {
    fn value(&self, time: f64) -> f64 {
        match self {
            Input::Function(f) => f(time),
            Input::ChFunction(f) => f.value(time),
        }
    }
}

/// `ChExternalFmu` in a system of its own (see the module documentation). Times in s; the
/// units of the states and variables are those of the FMU.
pub struct ExternalFmu {
    fmu: Box<dyn ModelExchange>,
    num_states: usize,
    initial_conditions: Vec<(String, f64)>,
    parameters_real: Vec<(String, f64)>,
    parameters_int: Vec<(String, i64)>,
    parameters_string: Vec<(String, String)>,
    inputs: Vec<(String, Input)>,
    initialized: bool,
    states: Vec<f64>,
    rhs: Option<Vec<f64>>,
    time: f64,
    log: String,
    debug: Option<Vec<String>>,
    /// Accept every name for `SetStringParameterValue` of an FMI 3 unit, as the compiled
    /// `ChFmu3Wrapper::checkParamString` does (a TODO that returns true). By default FMI 3
    /// string parameters get the check of FMI 2. Also ignore `SetDebugLogging(false, ...)`, as the
    /// compiled wrappers do (ChExternalFmu.cpp:453 and :749); by default it stops the messages.
    pub compiled_quirks: bool,
}

/// `IsState` of the importer: a variable named as the state of a derivative.
fn is_state(d: &Description, name: &str) -> bool {
    d.reference(name)
        .is_some_and(|r| d.variables.iter().any(|v| v.derivative == Some(r)))
}

impl ExternalFmu {
    /// `Load`: wrap a model-exchange FMU (FMI 2.0 or 3.0). Refuses a unit without model
    /// exchange, as `FmuUnit::Load` with `fmi2ModelExchange` or `MODEL_EXCHANGE` throws.
    pub fn load(fmu: Box<dyn ModelExchange>) -> Result<Self, String> {
        Self::load_from("", false, fmu)
    }

    /// `Load` after `SetVerbose(verbose)`, with the name of the FMU `file`, which [Self::log] then shows.
    pub fn load_from(
        file: &str,
        verbose: bool,
        fmu: Box<dyn ModelExchange>,
    ) -> Result<Self, String> {
        let d = fmu.description();
        if !d.model_exchange {
            return Err("the FMU does not provide model exchange".into());
        }
        let version = match d.version {
            Version::Fmi2 => "2.0",
            Version::Fmi3 => "3.0",
        };
        let log = if verbose {
            format!("\nLoading FMI {version} FMU: {file}\n\n")
        } else {
            String::new()
        };
        let num_states = d
            .variables
            .iter()
            .filter(|v| v.derivative.is_some())
            .count();
        Ok(Self {
            fmu,
            num_states,
            initial_conditions: Vec::new(),
            parameters_real: Vec::new(),
            parameters_int: Vec::new(),
            parameters_string: Vec::new(),
            inputs: Vec::new(),
            initialized: false,
            states: Vec::new(),
            rhs: None,
            time: 0.,
            log,
            debug: None,
            compiled_quirks: false,
        })
    }

    /// `GetNumStates`.
    pub fn num_states(&self) -> usize {
        self.num_states
    }

    pub fn description(&self) -> &Description {
        self.fmu.description()
    }

    /// What `Load` prints with `SetVerbose(true)`.
    pub fn log(&self) -> &str {
        &self.log
    }

    /// `SetDebugLogging`: whether the unit writes its messages, of these categories. None, unchanged, if the
    /// unit refuses.
    pub fn set_debug_logging(&mut self, on: bool, categories: &[String]) -> Option<()> {
        if on || !self.compiled_quirks {
            self.fmu.set_debug_logging(on, categories)?;
            self.debug = on.then(|| categories.to_vec());
        }
        Some(())
    }

    /// The categories of the messages that the unit was asked for, None while they are off.
    pub fn debug_logging(&self) -> Option<&[String]> {
        self.debug.as_deref()
    }

    /// `PrintFmuVariables`: the text of the variables with their types, sorted by name with their number in the
    /// description (FMI 2.0) or by value reference (FMI 3.0).
    pub fn variables_text(&self) -> String {
        let d = self.fmu.description();
        let fmi2 = d.version == Version::Fmi2;
        let mut variables: Vec<_> = d.variables.iter().zip(1usize..).collect();
        if fmi2 {
            variables.sort_by(|a, b| a.0.name.cmp(&b.0.name));
        } else {
            variables.sort_by_key(|v| v.0.value_reference);
        }
        let mut out = String::from("FMU variables\n");
        for (v, index) in variables {
            let ty = v.ty.name(d.version).unwrap_or("Unknown");
            let id = if fmi2 {
                format!("index: {index}")
            } else {
                format!("val ref: {}", v.value_reference)
            };
            let state = u8::from(is_state(d, &v.name));
            let derivative = u8::from(v.derivative.is_some());
            let _ = writeln!(
                out,
                "{}\ttype: {ty}  {id}\tstate? {state}  deriv? {derivative}\t",
                v.name
            );
        }
        out
    }

    pub fn is_initialized(&self) -> bool {
        self.initialized
    }

    /// The check of the C++ wrapper of the unit's standard; the error is its message.
    pub fn check(&self, kind: Check, name: &str) -> Result<(), String> {
        let d = self.fmu.description();
        let fmi = match d.version {
            Version::Fmi2 => "ChFmu2Wrapper",
            Version::Fmi3 => "ChFmu3Wrapper",
        };
        let what = match kind {
            Check::State => "checkState",
            Check::Input => "checkInput",
            Check::Real | Check::Int | Check::String if d.version == Version::Fmi2 => "checkParam",
            Check::Real => "checkParamReal",
            Check::Int => "checkParamInt",
            Check::String => "checkParamString",
        };
        if kind == Check::String && d.version == Version::Fmi3 && self.compiled_quirks {
            return Ok(());
        }
        let Some(v) = d.variable(name) else {
            return Err(format!("[{fmi}::{what}] variable '{name}' does not exist"));
        };
        let real = matches!(v.ty, Type::Float32 | Type::Float64);
        let integral = match d.version {
            Version::Fmi2 => v.ty == Type::Int32,
            Version::Fmi3 => matches!(
                v.ty,
                Type::Int32 | Type::UInt32 | Type::Int64 | Type::UInt64
            ),
        };
        let state = is_state(d, name);
        let parameter = !state
            && v.variability != Variability::Constant
            && (v.initial == Initial::Exact || v.causality == Causality::Input);
        let ok = match kind {
            Check::State => real && state,
            Check::Input => {
                real && v.causality == Causality::Input && v.variability == Variability::Continuous
            }
            Check::Real => real && parameter,
            Check::Int => integral && parameter,
            Check::String => v.ty == Type::String && parameter,
        };
        if ok {
            Ok(())
        } else {
            Err(format!("[{fmi}::{what}] illegal to set variable '{name}'"))
        }
    }

    /// The names that pass `kind`, sorted (`GetStatesList`, `GetRealParametersList`,
    /// `GetIntParametersList`, `GetRealInputsList` and the string parameters).
    pub fn list(&self, kind: Check) -> Vec<String> {
        let names: BTreeSet<&str> = self
            .fmu
            .description()
            .variables
            .iter()
            .map(|v| v.name.as_str())
            .filter(|n| self.check(kind, n).is_ok())
            .collect();
        names.into_iter().map(str::to_owned).collect()
    }

    fn before_initialize(&self, setter: &str, kind: Check, name: &str) -> Result<(), String> {
        if self.initialized {
            return Err(format!("{setter} cannot be called after Initialize()"));
        }
        self.check(kind, name).map_err(|e| format!("{setter}: {e}"))
    }

    /// The C++ `unordered_map::insert`: a name set again keeps its first value.
    fn record<T>(list: &mut Vec<(String, T)>, name: &str, value: T) {
        if !list.iter().any(|(n, _)| n == name) {
            list.push((name.to_owned(), value));
        }
    }

    /// `SetInitialCondition`: a Real state, before [Self::initialize].
    pub fn set_initial_condition(&mut self, name: &str, value: f64) -> Result<(), String> {
        self.before_initialize("SetInitialCondition", Check::State, name)?;
        if !value.is_finite() {
            return Err("SetInitialCondition: the value is not finite".into());
        }
        Self::record(&mut self.initial_conditions, name, value);
        Ok(())
    }

    /// `SetRealParameterValue`.
    pub fn set_real_parameter_value(&mut self, name: &str, value: f64) -> Result<(), String> {
        self.before_initialize("SetRealParameterValue", Check::Real, name)?;
        if !value.is_finite() {
            return Err("SetRealParameterValue: the value is not finite".into());
        }
        Self::record(&mut self.parameters_real, name, value);
        Ok(())
    }

    /// `SetIntParameterValue`.
    pub fn set_int_parameter_value(&mut self, name: &str, value: i32) -> Result<(), String> {
        self.before_initialize("SetIntParameterValue", Check::Int, name)?;
        Self::record(&mut self.parameters_int, name, value as i64);
        Ok(())
    }

    /// `SetStringParameterValue`.
    pub fn set_string_parameter_value(&mut self, name: &str, value: &str) -> Result<(), String> {
        self.before_initialize("SetStringParameterValue", Check::String, name)?;
        Self::record(&mut self.parameters_string, name, value.to_owned());
        Ok(())
    }

    /// `SetRealInputFunction` (`Input::Function`) and `SetRealInputChFunction`
    /// (`Input::ChFunction`): evaluated at each update and set on the FMU. As in the C++, which
    /// keeps one map per kind, a second input of the same kind and name is ignored, and a
    /// `std::function` input wins over a `ChFunction` of the same name.
    pub fn set_real_input(&mut self, name: &str, input: Input) -> Result<(), String> {
        let setter = match input {
            Input::Function(_) => "SetRealInputFunction",
            Input::ChFunction(_) => "SetRealInputChFunction",
        };
        self.before_initialize(setter, Check::Input, name)?;
        let same = |(n, i): &(String, Input)| {
            n == name
                && matches!(
                    (i, &input),
                    (Input::Function(_), Input::Function(_))
                        | (Input::ChFunction(_), Input::ChFunction(_))
                )
        };
        if !self.inputs.iter().any(same) {
            self.inputs.push((name.to_owned(), input));
        }
        Ok(())
    }

    /// `Initialize` (`SetupInitial` and `SetupInitialState`): initialization mode, the initial
    /// conditions, the real, integer and string parameters, then the states of the FMU. A
    /// value the FMU refuses is an error; the FMU is then left in initialization mode.
    pub fn initialize(&mut self) -> Result<(), String> {
        if self.initialized {
            return Err("the FMU is already initialized".into());
        }
        let fmu = &mut self.fmu;
        fmu.enter_initialization_mode()
            .ok_or("EnterInitializationMode failed")?;
        let refused = |n: &str| format!("the FMU refused the value of '{n}'");
        for (n, v) in self.initial_conditions.iter().chain(&self.parameters_real) {
            fmu.set(n, Value::Real(*v)).ok_or_else(|| refused(n))?;
        }
        for (n, v) in &self.parameters_int {
            fmu.set(n, Value::Integer(*v)).ok_or_else(|| refused(n))?;
        }
        for (n, v) in &self.parameters_string {
            fmu.set(n, Value::Text(v.clone()))
                .ok_or_else(|| refused(n))?;
        }
        fmu.exit_initialization_mode()
            .ok_or("ExitInitializationMode failed")?;
        let states = fmu.continuous_states();
        if states.len() != self.num_states {
            return Err("the FMU returned another number of states".into());
        }
        self.states = states;
        self.initialized = true;
        Ok(())
    }

    /// `GetInitialStates`: initializes the item if needed, then the current continuous states
    /// of the FMU (`SetInitialConditions`).
    pub fn initial_states(&mut self) -> Result<Vec<f64>, String> {
        if !self.initialized {
            self.initialize()?;
        }
        Ok(self.fmu.continuous_states())
    }

    /// `GetStates`.
    pub fn states(&self) -> &[f64] {
        &self.states
    }

    /// `GetRHS`: the derivatives of the last update (empty before the first step).
    pub fn rhs(&self) -> &[f64] {
        self.rhs.as_deref().unwrap_or(&[])
    }

    /// Time of the system (s).
    pub fn time(&self) -> f64 {
        self.time
    }

    /// The input values at `time`: one per name, the `std::function` of a name before its
    /// `ChFunction`.
    fn input_values(&self, time: f64) -> Vec<(&str, f64)> {
        let mut out: Vec<(&str, f64)> = Vec::new();
        let functions = self
            .inputs
            .iter()
            .filter(|(_, i)| matches!(i, Input::Function(_)));
        let ch = self
            .inputs
            .iter()
            .filter(|(_, i)| matches!(i, Input::ChFunction(_)));
        for (n, i) in functions.chain(ch) {
            if !out.iter().any(|(m, _)| m == n) {
                out.push((n.as_str(), i.value(time)));
            }
        }
        out
    }

    /// `ChExternalFmu::Update`: time, inputs, states, then the derivatives.
    fn update(&mut self, time: f64) -> Option<Vec<f64>> {
        let values: Vec<(String, f64)> = self
            .input_values(time)
            .into_iter()
            .map(|(n, v)| (n.to_owned(), v))
            .collect();
        self.fmu.set_time(time)?;
        for (n, v) in values {
            self.fmu.set(&n, Value::Real(v))?;
        }
        self.fmu.set_continuous_states(&self.states)?;
        let d = self.fmu.derivatives()?;
        (d.len() == self.num_states && d.iter().all(|x| x.is_finite())).then_some(d)
    }

    /// `ChSystem::DoStepDynamics(dt)` with this item alone. The first step updates the item at
    /// the current time; each step then advances `y += dt f` and updates at the new time. A
    /// refused update restores the states and time and returns `None`.
    pub fn step(&mut self, dt: f64) -> Option<()> {
        if !self.initialized || !(dt > 0. && dt.is_finite()) {
            return None;
        }
        let rhs = match self.rhs.clone() {
            Some(r) => r,
            None => {
                let r = self.update(self.time)?;
                self.rhs = Some(r.clone());
                r
            }
        };
        let previous = self.states.clone();
        for (y, f) in self.states.iter_mut().zip(&rhs) {
            *y += dt * f;
        }
        let time = self.time + dt;
        match self.update(time) {
            Some(r) => {
                self.rhs = Some(r);
                self.time = time;
                Some(())
            }
            None => {
                self.states = previous;
                let _ = self.fmu.set_continuous_states(&self.states);
                None
            }
        }
    }

    /// `GetRealVariable`.
    pub fn get_real_variable(&self, name: &str) -> Option<f64> {
        match self.fmu.get(name)? {
            Value::Real(x) => Some(x),
            _ => None,
        }
    }

    /// `GetIntVariable`.
    pub fn get_int_variable(&self, name: &str) -> Option<i64> {
        match self.fmu.get(name)? {
            Value::Integer(x) => Some(x),
            _ => None,
        }
    }

    /// `SetRealVariable`: passed to the FMU, which applies its access rules.
    pub fn set_real_variable(&mut self, name: &str, value: f64) -> Option<()> {
        value.is_finite().then_some(())?;
        self.fmu.set(name, Value::Real(value))
    }

    /// `SetIntVariable`, whose C++ argument is a `double` converted to `int` (toward zero).
    pub fn set_int_variable(&mut self, name: &str, value: f64) -> Option<()> {
        let int = i32::MIN as f64..=i32::MAX as f64;
        int.contains(&value.trunc()).then_some(())?;
        self.fmu.set(name, Value::Integer(value.trunc() as i64))
    }

    /// `GetVecVariable`, `GetQuatVariable`, `GetCoordsysVariable`, `GetFrameVariable` and
    /// `GetFrameMovingVariable`: the Real members of the family as `FmuChronoUnit` names them.
    pub fn get_family(&self, kind: FamilyKind, name: &str) -> Option<Family> {
        let values: Option<Vec<f64>> = kind
            .components(name)
            .iter()
            .map(|n| self.get_real_variable(n))
            .collect();
        Family::from_values(kind, &values?)
    }

    /// The setters of the families. A refused member leaves the FMU as it was.
    pub fn set_family(&mut self, name: &str, value: &Family) -> Option<()> {
        let kind = value.kind();
        let names = kind.components(name);
        let values = value.values();
        let d = self.fmu.description();
        if names.len() != values.len()
            || !values.iter().all(|x| x.is_finite())
            || names.iter().any(|n| {
                d.variable(n)
                    .is_none_or(|v| !matches!(v.ty, Type::Float32 | Type::Float64))
            })
        {
            return None;
        }
        let before = self.get_family(kind, name)?.values();
        for (i, (n, v)) in names.iter().zip(values).enumerate() {
            if self.fmu.set(n, Value::Real(v)).is_none() {
                for (n, v) in names[..i].iter().zip(before) {
                    self.fmu.set(n, Value::Real(v));
                }
                return None;
            }
        }
        Some(())
    }
}
