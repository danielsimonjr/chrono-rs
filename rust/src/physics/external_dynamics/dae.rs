//! `ChExternalDynamicsDAE`: a physics item that carries its own dynamics as the index-3 DAE
//! `M y'' + Cyᵀ λ = F(t, y, y')`, `C(t, y) = 0`, with the states `y` as positions, their derivatives as velocities
//! and the constraints as bilateral rows with Lagrange multipliers.
use super::{valid_count, FD_DELTA};

/// The callbacks of a class derived from `ChExternalDynamicsDAE`. Matrices are row-major. A callback that C++
/// requires and a derived class does not give (C++ throws `std::runtime_error`) returns `None` here, and the item or
/// the step that needs it is refused.
pub trait DaeModel: std::fmt::Debug + Send {
    /// A copy of the model, for the trial states of a step.
    fn clone_model(&self) -> Box<dyn DaeModel>;
    /// `InExplicitForm`: identity mass matrix (the C++ default is `false`, which needs [Self::mass_matrix]).
    fn in_explicit_form(&self) -> bool {
        false
    }
    /// `IsStiff`: the implicit timesteppers get the force Jacobians (default `false`).
    fn is_stiff(&self) -> bool {
        false
    }
    /// `IsRheonomous`: the constraints depend on time (default `false`).
    fn is_rheonomous(&self) -> bool {
        false
    }
    /// `GetNumStates`: the dimension of `y`.
    fn num_states(&self) -> usize;
    /// `GetNumStateDerivatives`: the dimension of `y'` and `y''` (default: as many as states).
    fn num_state_derivatives(&self) -> usize {
        self.num_states()
    }
    /// `GetNumAlgebraicConstraints` (default 0).
    fn num_constraints(&self) -> usize {
        0
    }
    /// `SetInitialConditions`: write `y0` and `y'0`.
    fn initial_conditions(&self, y0: &mut [f64], yd0: &mut [f64]);
    /// `CalculateMassMatrix`, evaluated once after the initial conditions. Required in implicit form.
    fn mass_matrix(&self, _m: &mut [f64]) -> Option<()> {
        None
    }
    /// `CalculateMassTimesVector`: write `M v` and return `Some(true)`, or `Some(false)` (the default) for the
    /// product with the stored mass matrix.
    fn mass_times_vector(&self, _v: &[f64], _mv: &mut [f64]) -> Option<bool> {
        Some(false)
    }
    /// `CalculateForce`: write `F(t, y, y')`.
    fn force(&mut self, time: f64, y: &[f64], yd: &[f64], f: &mut [f64]) -> Option<()>;
    /// `CalculateForceJacobians`: write `alpha dF/dy + beta dF/dy'` into `j` (zero on entry) and return
    /// `Some(true)`, or `Some(false)` (the default) for finite differences, which need as many states as derivatives.
    #[allow(clippy::too_many_arguments)]
    fn force_jacobians(
        &mut self,
        _time: f64,
        _y: &[f64],
        _yd: &[f64],
        _f: &[f64],
        _alpha: f64,
        _beta: f64,
        _j: &mut [f64],
    ) -> Option<bool> {
        Some(false)
    }
    /// `CalculateConstraintViolation`: write `c(t, y)`. Required with constraints.
    fn constraint_violation(&mut self, _time: f64, _y: &[f64], _c: &mut [f64]) -> Option<()> {
        None
    }
    /// `CalculateConstraintDerivative`: write `∂c/∂t` and return `Some(true)`, or `Some(false)` (the default) for a
    /// forward difference in time. Used only when rheonomous.
    fn constraint_derivative(
        &mut self,
        _time: f64,
        _y: &[f64],
        _c: &[f64],
        _ct: &mut [f64],
    ) -> Option<bool> {
        Some(false)
    }
    /// `CalculateConstraintJacobian`: write `∂c/∂y` (constraints × derivatives). Required with constraints.
    fn constraint_jacobian(
        &mut self,
        _time: f64,
        _y: &[f64],
        _c: &[f64],
        _j: &mut [f64],
    ) -> Option<()> {
        None
    }
    /// `IncrementState`: `x_new = x ⊕ dv`. Required when the counts of states and derivatives differ.
    fn increment_state(&self, _x: &[f64], _dv: &[f64], _x_new: &mut [f64]) -> Option<()> {
        None
    }
    /// `CalculateStateIncrement`: `dv = x_new ⊖ x`. Required when the counts of states and derivatives differ.
    fn state_increment(&self, _x: &[f64], _x_new: &[f64], _dv: &mut [f64]) -> Option<()> {
        None
    }
    /// `OnUpdate`: called before the force and the constraints of an update.
    fn on_update(&mut self, _time: f64, _y: &[f64], _yd: &[f64]) {}
}

impl Clone for Box<dyn DaeModel> {
    fn clone(&self) -> Self {
        self.clone_model()
    }
}

fn finite(v: &[f64]) -> bool {
    v.iter().all(|x| x.is_finite())
}

/// `ChExternalDynamicsDAE`: states, derivatives, accelerations, multipliers and the terms of the last update.
/// Construction runs both C++ initialization phases; the force, constraints and their Jacobian are zero until the
/// first update.
#[derive(Clone, Debug)]
pub struct ExternalDae {
    model: Box<dyn DaeModel>,
    y: Vec<f64>,
    yd: Vec<f64>,
    ydd: Vec<f64>,
    multipliers: Vec<f64>,
    mass: Option<Vec<f64>>,
    force: Vec<f64>,
    c: Vec<f64>,
    ct: Vec<f64>,
    jc: Vec<f64>,
    time: f64,
}

impl ExternalDae {
    /// The item with the initial conditions and (in implicit form) the mass matrix of the model. `None` for state,
    /// derivative or constraint counts outside their bounds ([super::MAX_STATES]), more constraints than
    /// derivatives, a missing mass matrix, or values that are not finite.
    pub fn new(model: Box<dyn DaeModel>) -> Option<Self> {
        let (ny, nyd, nc) = (
            model.num_states(),
            model.num_state_derivatives(),
            model.num_constraints(),
        );
        if !valid_count(ny, 1) || !valid_count(nyd, 1) || !valid_count(nc, 0) || nc > nyd {
            return None;
        }
        let (mut y, mut yd) = (vec![0.; ny], vec![0.; nyd]);
        model.initial_conditions(&mut y, &mut yd);
        let mass = if model.in_explicit_form() {
            None
        } else {
            let mut m = vec![0.; nyd * nyd];
            model.mass_matrix(&mut m)?;
            Some(m)
        };
        if !finite(&y) || !finite(&yd) || mass.as_deref().is_some_and(|m| !finite(m)) {
            return None;
        }
        Some(Self {
            model,
            y,
            yd,
            ydd: vec![0.; nyd],
            multipliers: vec![0.; nc],
            mass,
            force: vec![0.; nyd],
            c: vec![0.; nc],
            ct: vec![0.; nc],
            jc: vec![0.; nc * nyd],
            time: 0.,
        })
    }

    /// `InExplicitForm`.
    pub fn in_explicit_form(&self) -> bool {
        self.mass.is_none()
    }
    /// `IsStiff`.
    pub fn is_stiff(&self) -> bool {
        self.model.is_stiff()
    }
    /// `IsRheonomous`.
    pub fn is_rheonomous(&self) -> bool {
        self.model.is_rheonomous()
    }
    /// `GetNumStates` and `GetNumCoordsPosLevel`.
    pub fn num_states(&self) -> usize {
        self.y.len()
    }
    /// `GetNumStateDerivatives` and `GetNumCoordsVelLevel`.
    pub fn num_state_derivatives(&self) -> usize {
        self.yd.len()
    }
    /// `GetNumAlgebraicConstraints`, `GetNumConstraints` and `GetNumConstraintsBilateral`.
    pub fn num_constraints(&self) -> usize {
        self.c.len()
    }
    /// `GetInitialStates`.
    pub fn initial_states(&self) -> Vec<f64> {
        self.initial().0
    }
    /// `GetInitialStateDerivatives`.
    pub fn initial_state_derivatives(&self) -> Vec<f64> {
        self.initial().1
    }
    fn initial(&self) -> (Vec<f64>, Vec<f64>) {
        let (mut y, mut yd) = (vec![0.; self.y.len()], vec![0.; self.yd.len()]);
        self.model.initial_conditions(&mut y, &mut yd);
        (y, yd)
    }
    /// `GetStates`.
    pub fn states(&self) -> &[f64] {
        &self.y
    }
    /// `GetStateDerivatives`.
    pub fn state_derivatives(&self) -> &[f64] {
        &self.yd
    }
    /// The second derivatives of the last step (`IntStateGatherAcceleration`).
    pub fn state_accelerations(&self) -> &[f64] {
        &self.ydd
    }
    /// `GetForce`: the generalized force of the last update.
    pub fn force(&self) -> &[f64] {
        &self.force
    }
    /// The Lagrange multipliers of the last step (`IntStateGatherReactions`).
    pub fn multipliers(&self) -> &[f64] {
        &self.multipliers
    }
    /// The constraint violations, their time derivatives (zero unless rheonomous) and their Jacobian (row-major)
    /// of the last update.
    pub fn constraints(&self) -> (&[f64], &[f64], &[f64]) {
        (&self.c, &self.ct, &self.jc)
    }
    /// The mass matrix (row-major), `None` in explicit form (identity).
    pub fn mass_matrix(&self) -> Option<&[f64]> {
        self.mass.as_deref()
    }
    /// The model.
    pub fn model(&self) -> &dyn DaeModel {
        self.model.as_ref()
    }

    /// `Update`: `OnUpdate`, the force, the constraint violations, their Jacobian and (when rheonomous) their time
    /// derivative (`ComputeConstraintDerivative`). `None` if the model refuses or a value is not finite; the terms of
    /// the last update then stay.
    pub fn update(&mut self, time: f64) -> Option<()> {
        let (nyd, nc) = (self.yd.len(), self.c.len());
        self.model.on_update(time, &self.y, &self.yd);
        let mut force = vec![0.; nyd];
        self.model.force(time, &self.y, &self.yd, &mut force)?;
        let (mut c, mut jc, mut ct) = (vec![0.; nc], vec![0.; nc * nyd], vec![0.; nc]);
        if nc > 0 {
            self.model.constraint_violation(time, &self.y, &mut c)?;
            self.model.constraint_jacobian(time, &self.y, &c, &mut jc)?;
            if self.model.is_rheonomous()
                && !self
                    .model
                    .constraint_derivative(time, &self.y, &c, &mut ct)?
            {
                let mut shifted = vec![0.; nc];
                self.model
                    .constraint_violation(time + FD_DELTA, &self.y, &mut shifted)?;
                for (ct, (s, c)) in ct.iter_mut().zip(shifted.iter().zip(&c)) {
                    *ct = (s - c) / FD_DELTA;
                }
            }
        }
        if !finite(&force) || !finite(&c) || !finite(&jc) || !finite(&ct) {
            return None;
        }
        (self.force, self.c, self.jc, self.ct, self.time) = (force, c, jc, ct, time);
        Some(())
    }

    /// `ComputeForceJacobian`: `alpha dF/dy + beta dF/dy'` from the model, or by forward differences with
    /// [FD_DELTA] (refused when the counts of states and derivatives differ), at the state and time of the last
    /// update.
    pub fn compute_force_jacobian(&mut self, alpha: f64, beta: f64) -> Option<Vec<f64>> {
        let n = self.yd.len();
        let mut j = vec![0.; n * n];
        let time = self.time;
        if !self
            .model
            .force_jacobians(time, &self.y, &self.yd, &self.force, alpha, beta, &mut j)?
        {
            if self.y.len() != n {
                return None;
            }
            let mut f = vec![0.; n];
            for (factor, on_y) in [(alpha, true), (beta, false)] {
                for i in 0..n {
                    let slot = if on_y { &mut self.y } else { &mut self.yd };
                    slot[i] += FD_DELTA;
                    let result = self.model.force(time, &self.y, &self.yd, &mut f);
                    let slot = if on_y { &mut self.y } else { &mut self.yd };
                    slot[i] -= FD_DELTA;
                    result?;
                    for r in 0..n {
                        j[r * n + i] += (f[r] - self.force[r]) * (factor / FD_DELTA);
                    }
                }
            }
        }
        finite(&j).then_some(j)
    }

    /// The block `c_a M - J` of a correction `[c_a M + c_v dF/dv + c_x dF/dx]`: the mass of the variables and the
    /// `LoadKRMMatrices` block `-J` with `J = Kfactor dF/dy + Rfactor dF/dy'`, `Kfactor = -c_x`, `Rfactor = -c_v`
    /// (row-major). Only a stiff item adds `-J`.
    pub fn correction_matrix(&mut self, c_a: f64, c_v: f64, c_x: f64) -> Option<Vec<f64>> {
        let n = self.yd.len();
        let mut h = match &self.mass {
            Some(m) => m.iter().map(|m| c_a * m).collect(),
            None => vec![0.; n * n],
        };
        if self.mass.is_none() {
            for i in 0..n {
                h[i * n + i] = c_a;
            }
        }
        if self.is_stiff() {
            let j = self.compute_force_jacobian(-c_x, -c_v)?;
            for (h, j) in h.iter_mut().zip(j) {
                *h += -j;
            }
        }
        Some(h)
    }

    /// `IntStateGather`: the states as positions and their derivatives as velocities.
    pub fn int_state_gather(&self, x: &mut [f64], v: &mut [f64]) {
        x.copy_from_slice(&self.y);
        v.copy_from_slice(&self.yd);
    }

    /// `IntStateScatter`: take the states and derivatives, then [Self::update] at `time`.
    pub fn int_state_scatter(&mut self, x: &[f64], v: &[f64], time: f64) -> Option<()> {
        self.y.copy_from_slice(x);
        self.yd.copy_from_slice(v);
        self.update(time)
    }

    /// `IntStateGatherAcceleration`.
    pub fn int_state_gather_acceleration(&self, a: &mut [f64]) {
        a.copy_from_slice(&self.ydd);
    }
    /// `IntStateScatterAcceleration`.
    pub fn int_state_scatter_acceleration(&mut self, a: &[f64]) {
        self.ydd.copy_from_slice(a);
    }
    /// `IntStateGatherReactions`.
    pub fn int_state_gather_reactions(&self, l: &mut [f64]) {
        l.copy_from_slice(&self.multipliers);
    }
    /// `IntStateScatterReactions`.
    pub fn int_state_scatter_reactions(&mut self, l: &[f64]) {
        self.multipliers.copy_from_slice(l);
    }

    /// `IntStateIncrement`: `x_new = x + dv`, or `IncrementState` of the model when the counts differ.
    pub fn int_state_increment(&self, x_new: &mut [f64], x: &[f64], dv: &[f64]) -> Option<()> {
        if self.y.len() == self.yd.len() {
            for ((n, x), d) in x_new.iter_mut().zip(x).zip(dv) {
                *n = x + d;
            }
            return Some(());
        }
        self.model.increment_state(x, dv, x_new)
    }

    /// `IntStateGetIncrement`: `dv = x_new - x`, or `CalculateStateIncrement` of the model when the counts differ.
    pub fn int_state_get_increment(&self, x_new: &[f64], x: &[f64], dv: &mut [f64]) -> Option<()> {
        if self.y.len() == self.yd.len() {
            for ((d, n), x) in dv.iter_mut().zip(x_new).zip(x) {
                *d = n - x;
            }
            return Some(());
        }
        self.model.state_increment(x, x_new, dv)
    }

    /// `IntLoadResidual_F`: `R += c F`.
    pub fn load_residual_f(&self, r: &mut [f64], c: f64) {
        for (r, f) in r.iter_mut().zip(&self.force) {
            *r += c * f;
        }
    }

    /// `IntLoadResidual_Mv`: `R += c M w`, with `CalculateMassTimesVector` of the model when it gives one.
    pub fn load_residual_mv(&self, r: &mut [f64], w: &[f64], c: f64) -> Option<()> {
        let Some(m) = &self.mass else {
            for (r, w) in r.iter_mut().zip(w) {
                *r += c * w;
            }
            return Some(());
        };
        let n = self.yd.len();
        let mut mv = vec![0.; n];
        if !self.model.mass_times_vector(w, &mut mv)? {
            for (i, mv) in mv.iter_mut().enumerate() {
                *mv = (0..n).map(|j| m[i * n + j] * w[j]).sum();
            }
        }
        for (r, mv) in r.iter_mut().zip(mv) {
            *r += c * mv;
        }
        finite(r).then_some(())
    }

    /// `IntLoadLumpedMass_Md`: `Md += c diag(M)`. The lumping error is not changed, also for a mass matrix with
    /// off-diagonal terms (as in C++).
    pub fn load_lumped_mass(&self, md: &mut [f64], c: f64) {
        let n = self.yd.len();
        for (i, md) in md.iter_mut().enumerate() {
            *md += c * self.mass.as_ref().map_or(1., |m| m[i * n + i]);
        }
    }

    /// `IntLoadConstraint_C`: `Qc += c C`. The speed-level factor and the clamping are ignored, as in C++.
    pub fn load_constraint_c(&self, qc: &mut [f64], c: f64) {
        for (q, v) in qc.iter_mut().zip(&self.c) {
            *q += c * v;
        }
    }

    /// `IntLoadConstraint_Ct`: `Qc += c Ct` when rheonomous.
    pub fn load_constraint_ct(&self, qc: &mut [f64], c: f64) {
        if self.is_rheonomous() {
            for (q, v) in qc.iter_mut().zip(&self.ct) {
                *q += c * v;
            }
        }
    }

    /// `IntLoadResidual_CqL`: `R += c Cqᵀ L` with the Jacobian of the last update (`LoadConstraintJacobians`).
    pub fn load_residual_cql(&self, r: &mut [f64], l: &[f64], c: f64) {
        let n = self.yd.len();
        for (row, l) in self.jc.chunks_exact(n).zip(l) {
            for (r, j) in r.iter_mut().zip(row) {
                *r += j * (l * c);
            }
        }
    }

    /// `ChSystem::LoadConstraint_Cqv` on the rows of the item: `Qc += c Cq w`.
    pub fn load_constraint_cqv(&self, qc: &mut [f64], w: &[f64], c: f64) {
        let n = self.yd.len();
        for (q, row) in qc.iter_mut().zip(self.jc.chunks_exact(n)) {
            *q += c * row.iter().zip(w).map(|(j, w)| j * w).sum::<f64>();
        }
    }
}
