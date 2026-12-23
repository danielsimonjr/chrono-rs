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
    /// Keep what the compiled class keeps: the first value of a name set twice (the C++
    /// `unordered_map::insert`), a `std::function` input before a `ChFunction` of the same
    /// name, and every name for `SetStringParameterValue` of an FMI 3 unit
    /// (`ChFmu3Wrapper::checkParamString` returns true). By default the last value wins and
    /// FMI 3 string parameters get the checks of FMI 2.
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
        let d = fmu.description();
        if !d.model_exchange {
            return Err("the FMU does not provide model exchange".into());
        }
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

    fn record<T>(list: &mut Vec<(String, T)>, name: &str, value: T, first_wins: bool) {
        match list.iter().position(|(n, _)| n == name) {
            Some(_) if first_wins => {}
            Some(i) => list[i].1 = value,
            None => list.push((name.to_owned(), value)),
        }
    }

    /// `SetInitialCondition`: a Real state, before [Self::initialize].
    pub fn set_initial_condition(&mut self, name: &str, value: f64) -> Result<(), String> {
        self.before_initialize("SetInitialCondition", Check::State, name)?;
        if !value.is_finite() {
            return Err("SetInitialCondition: the value is not finite".into());
        }
        Self::record(
            &mut self.initial_conditions,
            name,
            value,
            self.compiled_quirks,
        );
        Ok(())
    }

    /// `SetRealParameterValue`.
    pub fn set_real_parameter_value(&mut self, name: &str, value: f64) -> Result<(), String> {
        self.before_initialize("SetRealParameterValue", Check::Real, name)?;
        if !value.is_finite() {
            return Err("SetRealParameterValue: the value is not finite".into());
        }
        Self::record(&mut self.parameters_real, name, value, self.compiled_quirks);
        Ok(())
    }

    /// `SetIntParameterValue`.
    pub fn set_int_parameter_value(&mut self, name: &str, value: i32) -> Result<(), String> {
        self.before_initialize("SetIntParameterValue", Check::Int, name)?;
        Self::record(
            &mut self.parameters_int,
            name,
            value as i64,
            self.compiled_quirks,
        );
        Ok(())
    }

    /// `SetStringParameterValue`.
    pub fn set_string_parameter_value(&mut self, name: &str, value: &str) -> Result<(), String> {
        self.before_initialize("SetStringParameterValue", Check::String, name)?;
        Self::record(
            &mut self.parameters_string,
            name,
            value.to_owned(),
            self.compiled_quirks,
        );
        Ok(())
    }

    /// `SetRealInputFunction` (`Input::Function`) and `SetRealInputChFunction`
    /// (`Input::ChFunction`): evaluated at each update and set on the FMU.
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
        if self.compiled_quirks {
            // One map per kind: a second input of the same kind and name is not inserted.
            if !self.inputs.iter().any(same) {
                self.inputs.push((name.to_owned(), input));
            }
        } else {
            self.inputs.retain(|(n, _)| n != name);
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

    /// The input values at `time`: one per name, the last set by default; with the compiled
    /// quirks the `std::function` of a name before its `ChFunction`.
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
        (value.is_finite() && value.abs() < 2_147_483_648.).then_some(())?;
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

    /// The setters of the families. All members are checked before any is set.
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
        for (n, v) in names.iter().zip(values) {
            self.fmu.set(n, Value::Real(v))?;
        }
        Some(())
    }
}
