//! `ChExternalDynamicsODE`: a physics item that carries its own dynamics as the ODE `y' = f(t, y)`, `y(t0) = y0`.
//! The states sit in the velocity part of the state vector with a unit mass, so a second-order timestepper
//! advances them as velocities whose acceleration is the right side; their position part is zero.
#[cfg(doc)]
use super::MAX_STATES;
use super::{valid_count, FD_DELTA};

/// The callbacks of a class derived from `ChExternalDynamicsODE`: number of states, stiffness, initial conditions,
/// right side and (optional) Jacobian. Units are those of the model: the right side of a state in units per second.
pub trait OdeModel: std::fmt::Debug + Send {
    /// A copy of the model, for the trial states of a step.
    fn clone_model(&self) -> Box<dyn OdeModel>;
    /// `GetNumStates`: the dimension of `y`, 1 to [MAX_STATES].
    fn num_states(&self) -> usize;
    /// `IsStiff`: with `true` the item gives the implicit timesteppers the Jacobian of the right side
    /// (the C++ default is `false`).
    fn is_stiff(&self) -> bool {
        false
    }
    /// `SetInitialConditions`: write `y0`.
    fn initial_conditions(&self, y0: &mut [f64]);
    /// `CalculateRHS`: write `rhs = f(t, y)`. `None` refuses the state; the step that asked then fails.
    fn rhs(&mut self, time: f64, y: &[f64], rhs: &mut [f64]) -> Option<()>;
    /// `CalculateJac`: write `df/dy` into `jac` (row-major, zero on entry) and return `Some(true)`, or return
    /// `Some(false)` (the C++ default) for the forward-difference Jacobian of `ComputeJac`. Used only when stiff.
    fn jacobian(&mut self, _time: f64, _y: &[f64], _rhs: &[f64], _jac: &mut [f64]) -> Option<bool> {
        Some(false)
    }
}

impl Clone for Box<dyn OdeModel> {
    fn clone(&self) -> Self {
        self.clone_model()
    }
}

/// `ChExternalDynamicsODE`: the states `y`, their right side `f(t, y)` and (when stiff) its Jacobian. Construction
/// runs both C++ initialization phases (`SetupInitial` and `SetupInitialState`), so the deprecated `Initialize`
/// has no counterpart. The right side is zero until the first update.
#[derive(Clone, Debug)]
pub struct ExternalOde {
    model: Box<dyn OdeModel>,
    states: Vec<f64>,
    rhs: Vec<f64>,
    jac: Vec<f64>,
}

impl ExternalOde {
    /// The item with the initial conditions of the model. `None` for a number of states outside 1 to
    /// [MAX_STATES] or initial states that are not finite.
    pub fn new(model: Box<dyn OdeModel>) -> Option<Self> {
        let n = model.num_states();
        if !valid_count(n, 1) {
            return None;
        }
        let mut states = vec![0.; n];
        model.initial_conditions(&mut states);
        if !states.iter().all(|y| y.is_finite()) {
            return None;
        }
        let jac = if model.is_stiff() {
            vec![0.; n * n]
        } else {
            vec![]
        };
        Some(Self {
            model,
            states,
            rhs: vec![0.; n],
            jac,
        })
    }

    /// `IsStiff`.
    pub fn is_stiff(&self) -> bool {
        self.model.is_stiff()
    }

    /// `GetNumStates`.
    pub fn num_states(&self) -> usize {
        self.states.len()
    }

    /// `GetNumCoordsPosLevel`: as many (zero) positions as states.
    pub fn num_coords_pos_level(&self) -> usize {
        self.states.len()
    }

    /// `GetInitialStates`: the initial conditions of the model.
    pub fn initial_states(&self) -> Vec<f64> {
        let mut y0 = vec![0.; self.states.len()];
        self.model.initial_conditions(&mut y0);
        y0
    }

    /// `GetStates`.
    pub fn states(&self) -> &[f64] {
        &self.states
    }

    /// `GetRHS`: the right side of the last update.
    pub fn rhs(&self) -> &[f64] {
        &self.rhs
    }

    /// The Jacobian `df/dy` of the last update (row-major), empty if not stiff.
    pub fn jacobian(&self) -> &[f64] {
        &self.jac
    }

    /// The model.
    pub fn model(&self) -> &dyn OdeModel {
        self.model.as_ref()
    }

    /// `Update`: the right side at `time` and the current states, then (when stiff) the Jacobian. `None` if the
    /// model refuses or returns a value that is not finite; the right side is then unchanged.
    pub fn update(&mut self, time: f64) -> Option<()> {
        let mut rhs = vec![0.; self.states.len()];
        self.model.rhs(time, &self.states, &mut rhs)?;
        if !rhs.iter().all(|f| f.is_finite()) {
            return None;
        }
        let previous = std::mem::replace(&mut self.rhs, rhs);
        if self.is_stiff() && self.compute_jac(time).is_none() {
            self.rhs = previous;
            return None;
        }
        Some(())
    }

    /// `ComputeJac`: the Jacobian of the model, or forward differences with [FD_DELTA], column by column, with the
    /// state restored as `(y + δ) - δ` as in C++.
    pub fn compute_jac(&mut self, time: f64) -> Option<()> {
        let n = self.states.len();
        let mut jac = vec![0.; n * n];
        if !self
            .model
            .jacobian(time, &self.states, &self.rhs, &mut jac)?
        {
            let mut perturbed = vec![0.; n];
            for i in 0..n {
                self.states[i] += FD_DELTA;
                let result = self.model.rhs(time, &self.states, &mut perturbed);
                self.states[i] -= FD_DELTA;
                result?;
                for r in 0..n {
                    jac[r * n + i] = (perturbed[r] - self.rhs[r]) * (1. / FD_DELTA);
                }
            }
        }
        if !jac.iter().all(|j| j.is_finite()) {
            return None;
        }
        self.jac = jac;
        Some(())
    }

    /// `IntStateGather`: zero positions and the states as velocities.
    pub fn int_state_gather(&self, x: &mut [f64], v: &mut [f64]) {
        x.fill(0.);
        v.copy_from_slice(&self.states);
    }

    /// `IntStateScatter`: take the velocities as states, then [Self::update] at `time`. The positions are ignored.
    pub fn int_state_scatter(&mut self, v: &[f64], time: f64) -> Option<()> {
        self.states.copy_from_slice(v);
        self.update(time)
    }

    /// `IntStateGatherAcceleration`: the right side of the last update.
    pub fn int_state_gather_acceleration(&self, a: &mut [f64]) {
        a.copy_from_slice(&self.rhs);
    }

    /// `IntLoadResidual_F`: `R += c f`.
    pub fn load_residual_f(&self, r: &mut [f64], c: f64) {
        for (r, f) in r.iter_mut().zip(&self.rhs) {
            *r += c * f;
        }
    }

    /// `IntLoadResidual_Mv`: `R += c w` (unit mass).
    pub fn load_residual_mv(&self, r: &mut [f64], w: &[f64], c: f64) {
        for (r, w) in r.iter_mut().zip(w) {
            *r += c * w;
        }
    }

    /// `IntLoadLumpedMass_Md`: `Md += c` (unit mass). The lumping error is not changed.
    pub fn load_lumped_mass(&self, md: &mut [f64], c: f64) {
        for m in md {
            *m += c;
        }
    }

    /// The block `c_a I - Rfactor J` that `LoadKRMMatrices` (with `Rfactor = -c_v`) and the unit mass of the
    /// variables put into the matrix of a correction `[c_a M + c_v dF/dv + c_x dF/dx]` (row-major). A stiff item adds
    /// `c_v J`; the item has no position term.
    pub fn correction_matrix(&self, c_a: f64, c_v: f64) -> Vec<f64> {
        let n = self.states.len();
        let mut h = vec![0.; n * n];
        if self.is_stiff() {
            for (h, j) in h.iter_mut().zip(&self.jac) {
                *h = -(-c_v) * j;
            }
        }
        for i in 0..n {
            h[i * n + i] += c_a;
        }
        h
    }
}
