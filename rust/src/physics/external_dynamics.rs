//! The external-dynamics items of a [System]: `ChExternalDynamicsODE` ([ExternalOde]) and `ChExternalDynamicsDAE`
//! ([ExternalDae]). Their states follow those of the bodies in the C++ state vector. Their blocks of the system
//! matrix (unit or own mass, force Jacobians, own constraints) share no entry with the bodies, so each step advances
//! them with the generic [Timestepper] over [Items], with the method and step of the bodies, and commits them only
//! when the step of the bodies succeeds. A callback reads the time and the states of its own item only, as the
//! C++ signatures do.
mod dae;
mod models;
mod ode;
pub use dae::{DaeModel, ExternalDae};
pub use models::{LinearOde, PendulumDae, RotorDae, VanDerPolOde};
pub use ode::{ExternalOde, OdeModel};

use super::{Error, System};
use crate::linear::LinearError;
use crate::timestepper::{
    ConstraintPenalty, Correction, ExplicitMethod, Integrable, Timestepper, TimestepperKind,
};

/// `ChExternalDynamicsODE::m_FD_delta` and `ChExternalDynamicsDAE::m_FD_delta`: the perturbation of the
/// finite-difference Jacobians and of `Ct`.
pub const FD_DELTA: f64 = 1e-8;

/// Largest number of states, state derivatives or constraints of one item (the dense blocks of an item then hold at
/// most 512² values).
pub const MAX_STATES: usize = 256;
/// Largest number of external items of one system.
pub const MAX_ITEMS: usize = 64;
/// Largest number of state derivatives of all the external items of one system (its blocks then hold at most
/// 4 × 512² values in a step, below 9 MiB).
pub const MAX_TOTAL_STATES: usize = 1024;

pub(super) fn valid_count(n: usize, min: usize) -> bool {
    (min..=MAX_STATES).contains(&n)
}

/// One external item.
#[derive(Clone, Debug)]
pub enum External {
    Ode(ExternalOde),
    Dae(ExternalDae),
}

impl External {
    fn sizes(&self) -> (usize, usize, usize) {
        match self {
            Self::Ode(o) => (o.num_states(), o.num_states(), 0),
            Self::Dae(d) => (
                d.num_states(),
                d.num_state_derivatives(),
                d.num_constraints(),
            ),
        }
    }
}

/// The external items of a system as one `ChIntegrableIIorder`: their states in order, the time of the system, and
/// whether an update was refused since the last gather.
#[derive(Clone, Debug, Default)]
pub struct Items {
    list: Vec<External>,
    // The index that the system gave each item, which a removal does not change.
    ids: Vec<usize>,
    next_id: usize,
    time: f64,
    failed: bool,
}

/// Offsets of each item in x, v and the multipliers.
fn offsets(list: &[External]) -> Vec<[usize; 3]> {
    let mut at = [0; 3];
    list.iter()
        .map(|item| {
            let here = at;
            let (n, nv, m) = item.sizes();
            at = [at[0] + n, at[1] + nv, at[2] + m];
            here
        })
        .collect()
}

impl Items {
    fn each(&self) -> impl Iterator<Item = (&External, [usize; 3], (usize, usize, usize))> {
        self.list
            .iter()
            .zip(offsets(&self.list))
            .map(|(item, at)| (item, at, item.sizes()))
    }

    /// `Update` of each item at `time` (the update of `ChSystem::Setup` before a step).
    pub fn update(&mut self, time: f64) -> Option<()> {
        self.time = time;
        for item in &mut self.list {
            match item {
                External::Ode(o) => o.update(time)?,
                External::Dae(d) => d.update(time)?,
            }
        }
        Some(())
    }

    fn solve_item(
        item: &mut External,
        system: &Correction,
        at: [usize; 3],
        (nv, m): (usize, usize),
    ) -> Option<(Vec<f64>, Vec<f64>)> {
        let [c_a, c_v, c_x] = system.factors;
        let r = &system.residual[at[1]..at[1] + nv];
        let qc = &system.constraints[at[2]..at[2] + m];
        let (h, jc) = match item {
            External::Ode(o) => (o.correction_matrix(c_a, c_v), Vec::new()),
            External::Dae(d) => (
                d.correction_matrix(c_a, c_v, c_x)?,
                d.constraints().2.to_vec(),
            ),
        };
        // [H, Cqᵀ; Cq, 0] [Dv; -L] = [R; -Qc].
        let size = nv + m;
        let mut a = vec![0.; size * size];
        for i in 0..nv {
            a[i * size..i * size + nv].copy_from_slice(&h[i * nv..(i + 1) * nv]);
        }
        for k in 0..m {
            for j in 0..nv {
                a[(nv + k) * size + j] = jc[k * nv + j];
                a[j * size + nv + k] = jc[k * nv + j];
            }
        }
        let b: Vec<f64> = r.iter().copied().chain(qc.iter().map(|q| -q)).collect();
        let z = crate::dense::solve_general(&a, &b, size)?;
        // solve_general zeroes the unknown of a dependent column: refuse a solution that misses its equations.
        let scale = a.iter().chain(&b).fold(1f64, |s, v| s.max(v.abs()));
        let largest = z.iter().fold(1f64, |s, v| s.max(v.abs()));
        for i in 0..size {
            let lhs: f64 = (0..size).map(|j| a[i * size + j] * z[j]).sum();
            if (lhs - b[i]).abs() > 1e-9 * scale * largest {
                return None;
            }
        }
        let dv = z[..nv].to_vec();
        let l = z[nv..].iter().map(|w| -w).collect();
        Some((dv, l))
    }
}

impl Integrable for Items {
    fn num_positions(&self) -> usize {
        self.list.iter().map(|i| i.sizes().0).sum()
    }
    fn num_velocities(&self) -> usize {
        self.list.iter().map(|i| i.sizes().1).sum()
    }
    fn num_constraints(&self) -> usize {
        self.list.iter().map(|i| i.sizes().2).sum()
    }
    fn state_gather(&self, x: &mut [f64], v: &mut [f64]) -> f64 {
        for (item, at, (n, nv, _)) in self.each() {
            let (x, v) = (&mut x[at[0]..at[0] + n], &mut v[at[1]..at[1] + nv]);
            match item {
                External::Ode(o) => o.int_state_gather(x, v),
                External::Dae(d) => d.int_state_gather(x, v),
            }
        }
        self.time
    }
    fn state_scatter(&mut self, x: &[f64], v: &[f64], time: f64, _full: bool) {
        self.time = time;
        let at = offsets(&self.list);
        for (item, at) in self.list.iter_mut().zip(at) {
            let (n, nv, _) = item.sizes();
            let (x, v) = (&x[at[0]..at[0] + n], &v[at[1]..at[1] + nv]);
            let done = match item {
                External::Ode(o) => o.int_state_scatter(v, time),
                External::Dae(d) => d.int_state_scatter(x, v, time),
            };
            self.failed |= done.is_none();
        }
    }
    fn state_gather_acceleration(&self, a: &mut [f64]) {
        for (item, at, (_, nv, _)) in self.each() {
            let a = &mut a[at[1]..at[1] + nv];
            match item {
                External::Ode(o) => o.int_state_gather_acceleration(a),
                External::Dae(d) => d.int_state_gather_acceleration(a),
            }
        }
    }
    fn state_scatter_acceleration(&mut self, a: &[f64]) {
        let at = offsets(&self.list);
        for (item, at) in self.list.iter_mut().zip(at) {
            let nv = item.sizes().1;
            // ChExternalDynamicsODE::IntStateScatterAcceleration does nothing.
            if let External::Dae(d) = item {
                d.int_state_scatter_acceleration(&a[at[1]..at[1] + nv]);
            }
        }
    }
    fn load_residual_f(&self, r: &mut [f64], c: f64) {
        for (item, at, (_, nv, _)) in self.each() {
            let r = &mut r[at[1]..at[1] + nv];
            match item {
                External::Ode(o) => o.load_residual_f(r, c),
                External::Dae(d) => d.load_residual_f(r, c),
            }
        }
    }
    fn load_residual_mv(&self, r: &mut [f64], w: &[f64], c: f64) {
        let mut failed = false;
        for (item, at, (_, nv, _)) in self.each() {
            let (r, w) = (&mut r[at[1]..at[1] + nv], &w[at[1]..at[1] + nv]);
            match item {
                External::Ode(o) => o.load_residual_mv(r, w, c),
                External::Dae(d) => failed |= d.load_residual_mv(r, w, c).is_none(),
            }
        }
        if failed {
            // A refused product poisons the residual, so the solve that reads it fails.
            r.fill(f64::NAN);
        }
    }
    fn state_solve_correction(
        &mut self,
        system: Correction,
        dv: &mut [f64],
        l: &mut [f64],
    ) -> Result<(), LinearError> {
        if self.failed
            || !system
                .residual
                .iter()
                .chain(system.constraints)
                .all(|v| v.is_finite())
        {
            return Err(LinearError::InvalidInput);
        }
        let at = offsets(&self.list);
        for (item, at) in self.list.iter_mut().zip(at) {
            let (_, nv, m) = item.sizes();
            let (d, multipliers) = Self::solve_item(item, &system, at, (nv, m))
                .ok_or(LinearError::NumericalBreakdown)?;
            dv[at[1]..at[1] + nv].copy_from_slice(&d);
            l[at[2]..at[2] + m].copy_from_slice(&multipliers);
        }
        Ok(())
    }
    fn state_gather_reactions(&self, l: &mut [f64]) {
        for (item, at, (_, _, m)) in self.each() {
            if let External::Dae(d) = item {
                d.int_state_gather_reactions(&mut l[at[2]..at[2] + m]);
            }
        }
    }
    fn state_scatter_reactions(&mut self, l: &[f64]) {
        let at = offsets(&self.list);
        for (item, at) in self.list.iter_mut().zip(at) {
            let m = item.sizes().2;
            if let External::Dae(d) = item {
                d.int_state_scatter_reactions(&l[at[2]..at[2] + m]);
            }
        }
    }
    fn state_increment_x(&self, x_new: &mut [f64], x: &[f64], dx: &[f64]) {
        let mut failed = false;
        for (item, at, (n, nv, _)) in self.each() {
            let (new, old, d) = (
                &mut x_new[at[0]..at[0] + n],
                &x[at[0]..at[0] + n],
                &dx[at[1]..at[1] + nv],
            );
            match item {
                External::Ode(_) => {
                    for ((y, x), d) in new.iter_mut().zip(old).zip(d) {
                        *y = x + d;
                    }
                }
                External::Dae(e) => failed |= e.int_state_increment(new, old, d).is_none(),
            }
        }
        if failed {
            x_new.fill(f64::NAN);
        }
    }
    fn load_residual_cql(&self, r: &mut [f64], l: &[f64], c: f64) {
        for (item, at, (_, nv, m)) in self.each() {
            if let External::Dae(d) = item {
                d.load_residual_cql(&mut r[at[1]..at[1] + nv], &l[at[2]..at[2] + m], c);
            }
        }
    }
    fn load_constraint_c(&self, qc: &mut [f64], c: f64, _c_vel: f64, _clamp: Option<f64>) {
        for (item, at, (_, _, m)) in self.each() {
            if let External::Dae(d) = item {
                d.load_constraint_c(&mut qc[at[2]..at[2] + m], c);
            }
        }
    }
    fn load_constraint_ct(&self, qc: &mut [f64], c: f64, _c_vel: f64) {
        for (item, at, (_, _, m)) in self.each() {
            if let External::Dae(d) = item {
                d.load_constraint_ct(&mut qc[at[2]..at[2] + m], c);
            }
        }
    }
    fn load_constraint_cqv(&self, qc: &mut [f64], w: &[f64], c: f64) {
        for (item, at, (_, nv, m)) in self.each() {
            if let External::Dae(d) = item {
                d.load_constraint_cqv(&mut qc[at[2]..at[2] + m], &w[at[1]..at[1] + nv], c);
            }
        }
    }
}

/// How the bodies of a step move, for the external items of the same step.
#[derive(Clone, Copy, Debug)]
pub(super) enum StepMethod {
    /// EULER_IMPLICIT_LINEARIZED.
    Linearized,
    /// One of the explicit methods, with the constraint penalty of the bodies and whether a projection follows.
    Explicit {
        method: ExplicitMethod,
        penalty: Option<ConstraintPenalty>,
        projected: bool,
    },
}

impl System {
    fn add_external(&mut self, item: External) -> Option<usize> {
        let total = self.external.num_velocities() + item.sizes().1;
        if self.external.list.len() >= MAX_ITEMS || total > MAX_TOTAL_STATES {
            return None;
        }
        let id = self.external.next_id;
        self.external.next_id += 1;
        self.external.list.push(item);
        self.external.ids.push(id);
        Some(id)
    }

    /// `ChSystem::RemoveOtherPhysicsItem` for an external item: it leaves the system with its states. Its index is not used
    /// again, and the other items keep theirs. False for an unknown or removed item.
    pub fn remove_external(&mut self, id: usize) -> bool {
        let Ok(place) = self.external.ids.binary_search(&id) else {
            return false;
        };
        self.external.list.remove(place);
        self.external.ids.remove(place);
        self.force_update();
        true
    }

    /// `ChSystem::RemoveAllOtherPhysicsItems` for the external items. Returns their number.
    pub fn remove_all_external(&mut self) -> usize {
        let count = self.external.list.len();
        self.external.list.clear();
        self.external.ids.clear();
        self.force_update();
        count
    }

    /// The indices of the external items that were not removed, in the order of [Self::external_items].
    pub fn external_ids(&self) -> &[usize] {
        &self.external.ids
    }

    /// The external item of index `id`.
    pub fn external_item(&self, id: usize) -> Option<&External> {
        let place = self.external.ids.binary_search(&id).ok()?;
        self.external.list.get(place)
    }

    /// `ChSystem::Add` of a `ChExternalDynamicsODE`. Returns the item index, or `None` when the system already holds
    /// [MAX_ITEMS] external items or the item would take the state derivatives above [MAX_TOTAL_STATES].
    pub fn add_external_ode(&mut self, item: ExternalOde) -> Option<usize> {
        self.add_external(External::Ode(item))
    }

    /// `ChSystem::Add` of a `ChExternalDynamicsDAE`. Returns the item index, or `None` when the system already holds
    /// [MAX_ITEMS] external items or the item would take the state derivatives above [MAX_TOTAL_STATES].
    pub fn add_external_dae(&mut self, item: ExternalDae) -> Option<usize> {
        self.add_external(External::Dae(item))
    }

    /// The external items that were not removed, in the order they were added.
    pub fn external_items(&self) -> &[External] {
        &self.external.list
    }

    /// The ODE item of index `id`.
    pub fn external_ode(&self, id: usize) -> Option<&ExternalOde> {
        match self.external_item(id)? {
            External::Ode(o) => Some(o),
            External::Dae(_) => None,
        }
    }

    /// The DAE item of index `id`.
    pub fn external_dae(&self, id: usize) -> Option<&ExternalDae> {
        match self.external_item(id)? {
            External::Dae(d) => Some(d),
            External::Ode(_) => None,
        }
    }

    /// The external items advanced by `dt` with the method of the bodies, without changing the system. `Ok(None)`
    /// without items. A refused update or a singular block fails with [Error::InvalidExternal]. A projected step
    /// refuses DAE constraints, and a penalty step a DAE in implicit form, with [Error::InvalidEnvironment]: their
    /// bodies use a lumped PSOR projection or a lumped mass that a dense block solve would not reproduce.
    pub(super) fn external_trial(
        &self,
        dt: f64,
        method: StepMethod,
    ) -> Result<Option<Items>, Error> {
        if self.external.list.is_empty() {
            return Ok(None);
        }
        let mut items = self.external.clone();
        items.failed = false;
        let (kind, penalty) = match method {
            StepMethod::Linearized => (TimestepperKind::EulerImplicitLinearized, None),
            StepMethod::Explicit {
                method,
                penalty,
                projected,
            } => {
                let constrained = items.num_constraints() > 0;
                let lumped = penalty.is_some()
                    && items
                        .list
                        .iter()
                        .any(|i| matches!(i, External::Dae(d) if !d.in_explicit_form()));
                if (projected && constrained) || lumped {
                    return Err(Error::InvalidEnvironment);
                }
                (TimestepperKind::Explicit(method), penalty)
            }
        };
        items.update(self.time).ok_or(Error::InvalidExternal)?;
        let mut stepper = Timestepper::new(kind, items).map_err(|_| Error::InvalidExternal)?;
        stepper
            .set_constraints_as_penalty(penalty)
            .map_err(|_| Error::InvalidStep)?;
        stepper.advance(dt).map_err(|_| Error::InvalidExternal)?;
        let items = stepper.into_integrable();
        if items.failed {
            return Err(Error::InvalidExternal);
        }
        Ok(Some(items))
    }

    /// Keep the items of an accepted step.
    pub(super) fn external_commit(&mut self, trial: Option<Items>) {
        if let Some(items) = trial {
            self.external = items;
        }
    }
}
