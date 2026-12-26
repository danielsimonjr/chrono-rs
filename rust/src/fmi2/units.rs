//! The FMI 2.0 component life cycle of fmu-forge's `FmuComponentBase` for the
//! Chrono::Vehicle units, shared by the native library and the Wasm module.
//!
//! A [Model] holds the bound variables of one unit. [Component] adds the machine
//! state, the access rules of `FmuVariable::IsSetAllowed`, the pre- and post-step
//! callbacks around `DoStep` and `GetDerivatives`, and the model description that
//! the C++ writes at build time. Value references are those of that description.
use crate::fmi3::{Description, Exporter, FamilyKind, MachineState, Type, Value};
use crate::math::{Frame, Quat, Vec3};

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

    /// The model, for settings that are no FMI variables.
    pub fn model_mut(&mut self) -> &mut M {
        &mut self.model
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

/// The family accessors of `FmuChronoUnit` (ChFmuForgeImport.h, FMI 2 and FMI 3): a
/// ChVector3d is `name.x|y|z`, a ChQuaternion `name.e0..e3`, a ChCoordsys or ChFrame
/// `name.pos` and `name.rot`, a ChFrameMoving also `name.pos_dt` and `name.rot_dt`, all
/// Real (Float64) variables of the unit.
impl<M: Model + Clone> Component<M> {
    /// The values of a family member, in the order of [`FamilyKind::components`]. `None`
    /// if a component is missing or not Real.
    pub fn get_family(&self, kind: FamilyKind, name: &str) -> Option<Vec<f64>> {
        self.description
            .family_references(kind, name)?
            .into_iter()
            .map(|r| match self.get(Type::Float64, r)? {
                Value::Real(x) => Some(x),
                _ => None,
            })
            .collect()
    }

    /// Set the components of a family member in order. A missing component, a refused
    /// variable or a refused value leaves the component unchanged (the C++ class stops
    /// at the first refusal with the earlier components set).
    pub fn set_family(&mut self, kind: FamilyKind, name: &str, values: &[f64]) -> Option<()> {
        let references = self.description.family_references(kind, name)?;
        if values.len() != references.len() {
            return None;
        }
        let saved = self.model.clone();
        for (r, &x) in references.iter().zip(values) {
            if self.set(Type::Float64, *r, Value::Real(x)).is_none() {
                self.model = saved;
                return None;
            }
        }
        Some(())
    }

    /// `GetVecVariable`.
    pub fn get_vec(&self, name: &str) -> Option<Vec3> {
        let v = self.get_family(FamilyKind::Vector, name)?;
        Some(Vec3::new(v[0], v[1], v[2]))
    }

    /// `SetVecVariable`.
    pub fn set_vec(&mut self, name: &str, v: Vec3) -> Option<()> {
        self.set_family(FamilyKind::Vector, name, &[v.x, v.y, v.z])
    }

    /// `GetQuatVariable`.
    pub fn get_quat(&self, name: &str) -> Option<Quat> {
        let q = self.get_family(FamilyKind::Quaternion, name)?;
        Some(Quat::new(q[0], q[1], q[2], q[3]))
    }

    /// `SetQuatVariable`.
    pub fn set_quat(&mut self, name: &str, q: Quat) -> Option<()> {
        self.set_family(FamilyKind::Quaternion, name, &[q.w, q.x, q.y, q.z])
    }

    /// `GetCoordsysVariable`; also `GetFrameVariable`, whose ChFrame is built from it.
    pub fn get_coordsys(&self, name: &str) -> Option<Frame> {
        let c = self.get_family(FamilyKind::Coordsys, name)?;
        Some(Frame::new(
            Vec3::new(c[0], c[1], c[2]),
            Quat::new(c[3], c[4], c[5], c[6]),
        ))
    }

    /// `SetCoordsysVariable`; also `SetFrameVariable`, which sets the coordinate system
    /// of the frame.
    pub fn set_coordsys(&mut self, name: &str, frame: Frame) -> Option<()> {
        let (p, q) = (frame.position, frame.rotation);
        self.set_family(
            FamilyKind::Coordsys,
            name,
            &[p.x, p.y, p.z, q.w, q.x, q.y, q.z],
        )
    }

    /// `GetFrameMovingVariable`: the frame, `pos_dt` and `rot_dt`.
    pub fn get_frame_moving(&self, name: &str) -> Option<(Frame, Vec3, Quat)> {
        let f = self.get_family(FamilyKind::FrameMoving, name)?;
        Some((
            Frame::new(
                Vec3::new(f[0], f[1], f[2]),
                Quat::new(f[3], f[4], f[5], f[6]),
            ),
            Vec3::new(f[7], f[8], f[9]),
            Quat::new(f[10], f[11], f[12], f[13]),
        ))
    }

    /// `SetFrameMovingVariable`: the frame, `pos_dt` and `rot_dt`.
    pub fn set_frame_moving(
        &mut self,
        name: &str,
        frame: Frame,
        pos_dt: Vec3,
        rot_dt: Quat,
    ) -> Option<()> {
        let (p, q) = (frame.position, frame.rotation);
        let values = [
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, pos_dt.x, pos_dt.y, pos_dt.z, rot_dt.w, rot_dt.x,
            rot_dt.y, rot_dt.z,
        ];
        self.set_family(FamilyKind::FrameMoving, name, &values)
    }
}
