//! The FMI 2.0 component life cycle of fmu-forge's `FmuComponentBase` for the
//! Chrono::Vehicle units, shared by the native library and the Wasm module.
//!
//! A [Model] holds the bound variables of one unit. [Component] adds the machine
//! state, the access rules of `FmuVariable::IsSetAllowed`, the pre- and post-step
//! callbacks around `DoStep` and `GetDerivatives`, and the model description that
//! the C++ writes at build time. Value references are those of that description.
use crate::fmi3::{Description, Exporter, MachineState, Type, Value};

/// Largest number of internal steps of one communication interval.
pub const MAX_STEPS: f64 = 1e5;

/// One Chrono::Vehicle FMU without its life cycle.
pub trait Model {
    /// The variable table in the order of the C++ constructor, with its values.
    fn table(&self) -> Result<Exporter, String>;
    /// Current value of a variable.
    fn get(&self, name: &str) -> Option<Value>;
    /// Store a value. `None` refuses it and leaves the model unchanged.
    fn set(&mut self, name: &str, value: Value) -> Option<()>;
    /// `exitInitializationModeIMPL`: build the model from its parameters.
    fn initialize(&mut self) -> Option<()>;
    /// Pre-step callback (`Synchronize...`).
    fn synchronize(&mut self, time: f64);
    /// Post-step callback (`Calculate...Outputs`).
    fn outputs(&mut self);
    /// `doStepIMPL`: advance `time` to `current + interval`.
    fn advance(&mut self, time: &mut f64, current: f64, interval: f64) -> Option<()>;
    /// Model exchange: states, `getDerivativesIMPL` and their count.
    fn states(&self) -> Vec<f64> {
        Vec::new()
    }
    fn set_states(&mut self, _x: &[f64]) -> Option<()> {
        None
    }
    fn derivatives(&mut self) -> Vec<f64> {
        Vec::new()
    }
}

/// The fixed-step loop of the vehicle units' `doStepIMPL`:
/// `h = min(current + interval - time, min(interval, step_size))`.
pub fn fixed_steps(
    time: &mut f64,
    current: f64,
    interval: f64,
    step_size: f64,
    mut step: impl FnMut(f64, f64) -> Option<()>,
) -> Option<()> {
    if !(interval > 0. && step_size > 0. && current.is_finite() && interval.is_finite())
        || interval / step_size > MAX_STEPS
    {
        return None;
    }
    let end = current + interval;
    while *time < end {
        let h = (end - *time).min(interval.min(step_size));
        step(*time, h)?;
        *time += h;
    }
    Some(())
}

/// A unit with the FMI 2.0 life cycle.
#[derive(Clone, Debug)]
pub struct Component<M> {
    model: M,
    description: Description,
    state: MachineState,
    time: f64,
}

impl<M: Model> Component<M> {
    /// Instantiate (`fmi2Instantiate`): the description is built from the
    /// constructor values, as the C++ writes it at build time.
    pub fn new(model: M) -> Result<Self, String> {
        let description = model.table()?.description()?;
        Ok(Self {
            model,
            description,
            state: MachineState::Instantiated,
            time: 0.,
        })
    }

    pub fn description(&self) -> &Description {
        &self.description
    }

    pub fn model(&self) -> &M {
        &self.model
    }

    pub fn state(&self) -> MachineState {
        self.state
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    fn variable(&self, ty: Type, reference: u32) -> Option<&crate::fmi3::Variable> {
        self.description
            .variables
            .iter()
            .find(|v| v.ty == ty && v.value_reference == reference)
    }

    pub fn enter_initialization_mode(&mut self) -> Option<()> {
        (self.state == MachineState::Instantiated)
            .then(|| self.state = MachineState::InitializationMode)
    }

    /// Build the model; a failure keeps the component in initialization mode.
    pub fn exit_initialization_mode(&mut self) -> Option<()> {
        if self.state != MachineState::InitializationMode {
            return None;
        }
        self.model.initialize()?;
        self.state = MachineState::StepCompleted;
        Some(())
    }

    /// `fmi2GetReal`, `fmi2GetInteger`, `fmi2GetBoolean`, `fmi2GetString` by type and reference.
    pub fn get(&self, ty: Type, reference: u32) -> Option<Value> {
        let v = self.variable(ty, reference)?;
        self.model.get(&v.name)
    }

    /// `fmi2SetReal` and the other setters: refused when `IsSetAllowed` of the
    /// description's standard refuses the variable in the current state or the
    /// model refuses the value.
    pub fn set(&mut self, ty: Type, reference: u32, value: Value) -> Option<()> {
        let v = self.variable(ty, reference)?;
        if !v.is_set_allowed(self.description.version, self.state) {
            return None;
        }
        let name = v.name.clone();
        self.model.set(&name, value)
    }

    /// Reference of a variable of the description by name.
    pub fn reference(&self, name: &str) -> Option<(Type, u32)> {
        let v = self.description.variable(name)?;
        Some((v.ty, v.value_reference))
    }

    /// `fmi2DoStep`. A refused step leaves the state of the component.
    pub fn do_step(&mut self, current: f64, interval: f64) -> Option<()> {
        if self.state != MachineState::StepCompleted || !self.description.cosimulation {
            return None;
        }
        self.model.synchronize(self.time);
        let mut time = self.time;
        let status = self.model.advance(&mut time, current, interval);
        self.model.outputs();
        status?;
        self.time = time;
        Some(())
    }

    /// `fmi2SetTime` (model exchange).
    pub fn set_time(&mut self, time: f64) -> Option<()> {
        (time.is_finite() && self.description.model_exchange).then(|| self.time = time)
    }

    pub fn continuous_states(&self) -> Vec<f64> {
        self.model.states()
    }

    pub fn set_continuous_states(&mut self, x: &[f64]) -> Option<()> {
        if !self.description.model_exchange
            || x.len() != self.model.states().len()
            || !x.iter().all(|v| v.is_finite())
        {
            return None;
        }
        self.model.set_states(x)
    }

    /// `fmi2GetDerivatives`: the pre-step callback, the derivatives and the post-step callback.
    pub fn derivatives(&mut self) -> Option<Vec<f64>> {
        if !self.description.model_exchange || self.state == MachineState::Instantiated {
            return None;
        }
        self.model.synchronize(self.time);
        let d = self.model.derivatives();
        self.model.outputs();
        Some(d)
    }

    pub fn terminate(&mut self) -> Option<()> {
        (self.state == MachineState::StepCompleted).then(|| self.state = MachineState::Terminated)
    }
}
