//! ChLinkTSDA, from src/chrono/physics/ChLinkTSDA.cpp: a translational spring-damper-actuator between a point of
//! body 1 and a point of body 2, with a linear law or a force functor, and optional internal states that follow an ODE.
//!
//! [LinkTsda::update] is `ChLinkTSDA::Update` on two body states: the length and its rate, the force, the generalized
//! force `Q` (force on body 1 in world axes, torque on body 1 in its axes, the same for body 2, then the right-hand
//! side of the ODE) and, for a stiff link, the Jacobians `K = dQ/dx` and `R = dQ/dv` by forward differences. A
//! functor outside of Rust evaluates the same samples: [LinkTsda::samples] lists the states at which `Q` is needed
//! and [LinkTsda::finish] takes the answers.
//!
//! Units: metres, seconds, newtons. A positive force pushes the two points apart.
use super::difference::{perturbed, Jacobians};
use crate::{
    archive::{Reader, Writer},
    joints::LockBodyState,
    json::Value,
    math::{Frame, Quat, Vec3},
    tsda::ForceLaw,
};
use std::sync::Arc;

/// What a force functor or an ODE sees of the link: the arguments of `ForceFunctor::evaluate` and the values that C++
/// reads through `link`.
#[derive(Clone, Debug, PartialEq)]
pub struct TsdaSample {
    /// Current time in seconds.
    pub time: f64,
    /// Undeformed length in metres.
    pub rest_length: f64,
    /// Current length in metres.
    pub length: f64,
    /// Rate of change of the length in m/s, positive when extending.
    pub velocity: f64,
    /// The internal states of the ODE.
    pub states: Vec<f64>,
    /// The two points in world axes.
    pub points: [Vec3; 2],
}

/// `ChLinkTSDA::ForceFunctor`.
pub trait TsdaForce: Send + Sync {
    /// The spring-damper force in N at `sample`.
    fn evaluate(&self, sample: &TsdaSample) -> f64;
    /// `exportJSON`: None, the JSON null of the C++ base class, unless the functor describes itself.
    fn export_json(&self) -> Option<Value> {
        None
    }
}

/// The force functors of `ChForceFunctors.h`. As in C++ the rest length is that of the link.
impl TsdaForce for ForceLaw {
    fn evaluate(&self, s: &TsdaSample) -> f64 {
        self.force_from(s.rest_length, s.length, s.velocity)
    }
}

/// `ChLinkTSDA::ODE`: `y' = f(t, y)`, `y(0) = y0`.
pub trait TsdaOde: Send + Sync {
    /// `GetNumStates` and `SetInitialConditions`: `y0`, whose length is the number of states.
    fn initial_conditions(&self, link: &LinkTsda) -> Vec<f64>;
    /// `CalculateRHS`: `f(t, y)`, one value for each state.
    fn rhs(&self, sample: &TsdaSample) -> Vec<f64>;
    /// `CalculateJac`: the rows of `df/dy`, or None to keep the forward differences. `rhs` is `f` at `sample`.
    fn jacobian(&self, _sample: &TsdaSample, _rhs: &[f64]) -> Option<Vec<Vec<f64>>> {
        None
    }
}

/// A force and an ODE that are linear in the states `y` and in `u = (1, time in s, length less rest length in m, velocity
/// in m/s)`: `y' = matrix y + input u` and the force `output y + direct u` in N.
#[derive(Clone, Debug, PartialEq)]
pub struct LinearOde {
    initial: Vec<f64>,
    matrix: Vec<Vec<f64>>,
    input: Vec<[f64; 4]>,
    output: Vec<f64>,
    direct: [f64; 4],
}

impl LinearOde {
    /// None unless there are 1 to [LinkTsda::MAX_STATES] states, a square matrix with one row, one row of `input` and one
    /// factor of `output` for each, and finite numbers.
    pub fn new(
        initial: Vec<f64>,
        matrix: Vec<Vec<f64>>,
        input: Vec<[f64; 4]>,
        output: Vec<f64>,
        direct: [f64; 4],
    ) -> Option<Self> {
        let n = initial.len();
        let sizes = (1..=LinkTsda::MAX_STATES).contains(&n)
            && [matrix.len(), input.len(), output.len()] == [n; 3]
            && matrix.iter().all(|row| row.len() == n);
        let finite = (initial.iter().chain(&output).chain(&direct))
            .chain(matrix.iter().flatten())
            .chain(input.iter().flatten())
            .all(|v| v.is_finite());
        (sizes && finite).then_some(Self {
            initial,
            matrix,
            input,
            output,
            direct,
        })
    }

    fn sum(s: &TsdaSample, of_input: &[f64; 4], of_states: &[f64]) -> f64 {
        let u = [1., s.time, s.length - s.rest_length, s.velocity];
        let terms = of_input
            .iter()
            .zip(&u)
            .chain(of_states.iter().zip(&s.states));
        terms.fold(0., |sum, (a, b)| sum + a * b)
    }
}

impl TsdaForce for LinearOde {
    fn evaluate(&self, s: &TsdaSample) -> f64 {
        Self::sum(s, &self.direct, &self.output)
    }
}

impl TsdaOde for LinearOde {
    fn initial_conditions(&self, _link: &LinkTsda) -> Vec<f64> {
        self.initial.clone()
    }

    fn rhs(&self, s: &TsdaSample) -> Vec<f64> {
        let rows = self.input.iter().zip(&self.matrix);
        rows.map(|(input, row)| Self::sum(s, input, row)).collect()
    }

    fn jacobian(&self, _sample: &TsdaSample, _rhs: &[f64]) -> Option<Vec<Vec<f64>>> {
        Some(self.matrix.clone())
    }
}

/// The answer of a functor and an ODE at one [TsdaSample].
#[derive(Clone, Debug, PartialEq)]
pub struct TsdaResponse {
    /// Force in N; None takes the linear law of the link.
    pub force: Option<f64>,
    /// `f(t, y)`, one value for each state.
    pub rhs: Vec<f64>,
}

/// The direction from point 2 to point 1, their distance (m) and its rate (m/s). Points that coincide have the
/// direction +X, as `ChVector3::GetNormalized` gives it.
pub(crate) fn span(points: [Vec3; 2], speeds: [Vec3; 2]) -> (Vec3, f64, f64) {
    let delta = points[0] - points[1];
    let length = delta.norm_squared().sqrt();
    let dir = if length < f64::MIN_POSITIVE {
        Vec3::X
    } else {
        delta / length
    };
    (dir, length, dir.dot(speeds[0] - speeds[1]))
}

/// ChLinkTSDA between body 1 and body 2.
#[derive(Clone)]
pub struct LinkTsda {
    local: [Vec3; 2],
    points: [Vec3; 2],
    auto_rest_length: bool,
    rest_length: f64,
    length: f64,
    length_dt: f64,
    stiff: bool,
    k: f64,
    r: f64,
    f: f64,
    disabled: bool,
    broken: bool,
    compiled: bool,
    functor: Option<Arc<dyn TsdaForce>>,
    force: f64,
    reaction: Vec3,
    ode: Option<Arc<dyn TsdaOde>>,
    states: Vec<f64>,
    q: Vec<f64>,
    jacobians: Option<Jacobians>,
}

impl std::fmt::Debug for LinkTsda {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("LinkTsda")
            .field("points", &self.points)
            .field("rest_length", &self.rest_length)
            .field("length", &self.length)
            .field("force", &self.force)
            .field("states", &self.states)
            .field("stiff", &self.stiff)
            .finish_non_exhaustive()
    }
}

impl Default for LinkTsda {
    fn default() -> Self {
        Self::new()
    }
}

impl LinkTsda {
    /// Most internal states of a link.
    pub const MAX_STATES: usize = 64;

    /// `ChLinkTSDA()`: no force, automatic rest length, not stiff.
    pub fn new() -> Self {
        Self {
            local: [Vec3::ZERO; 2],
            points: [Vec3::ZERO; 2],
            auto_rest_length: true,
            rest_length: 0.,
            length: 0.,
            length_dt: 0.,
            stiff: false,
            k: 0.,
            r: 0.,
            f: 0.,
            disabled: false,
            broken: false,
            compiled: false,
            functor: None,
            force: 0.,
            reaction: Vec3::ZERO,
            ode: None,
            states: Vec::new(),
            q: vec![0.; 12],
            jacobians: None,
        }
    }

    /// `Initialize(body1, body2, local, loc1, loc2)`: the points in the axes of their bodies (`local`) or in world
    /// axes. Without [Self::set_rest_length] the rest length becomes the current length. False, with the link
    /// unchanged, for a value that is not finite.
    pub fn initialize(
        &mut self,
        bodies: &[LockBodyState; 2],
        local: bool,
        points: [Vec3; 2],
    ) -> bool {
        if !bodies.iter().all(LockBodyState::valid) || !points.iter().all(|p| p.is_finite()) {
            return false;
        }
        let frames = bodies.map(|b| Frame {
            position: b.position,
            rotation: b.rotation,
        });
        let (local, world) = if local {
            let world = [0, 1].map(|i| frames[i].transform_point(points[i]));
            (points, world)
        } else {
            let local = [0, 1].map(|i| frames[i].inverse_transform_point(points[i]));
            (local, points)
        };
        let (_, length, _) = span(world, [Vec3::ZERO; 2]);
        if !length.is_finite() || !local.iter().all(|p| p.is_finite()) {
            return false;
        }
        (self.local, self.points, self.length) = (local, world, length);
        if self.auto_rest_length {
            self.rest_length = length;
        }
        true
    }

    /// `SetRestLength`: ends the automatic rest length. False, unchanged, for a length that is not finite.
    pub fn set_rest_length(&mut self, length: f64) -> bool {
        if length.is_finite() {
            (self.auto_rest_length, self.rest_length) = (false, length);
        }
        length.is_finite()
    }

    /// `SetSpringCoefficient` in N/m, `SetDampingCoefficient` in N·s/m and `SetActuatorForce` in N: the linear law,
    /// which acts without a force functor. False, unchanged, for a value that is not finite.
    pub fn set_spring_coefficient(&mut self, k: f64) -> bool {
        if k.is_finite() {
            self.k = k;
        }
        k.is_finite()
    }

    /// `SetDampingCoefficient`; see [Self::set_spring_coefficient].
    pub fn set_damping_coefficient(&mut self, r: f64) -> bool {
        if r.is_finite() {
            self.r = r;
        }
        r.is_finite()
    }

    /// `SetActuatorForce`; see [Self::set_spring_coefficient].
    pub fn set_actuator_force(&mut self, f: f64) -> bool {
        if f.is_finite() {
            self.f = f;
        }
        f.is_finite()
    }

    /// `IsStiff(val)`: a stiff link evaluates its Jacobians at each update. A link that is no longer stiff has none;
    /// with the compiled quirks it keeps the last ones, which `LoadKRMMatrices` goes on to load.
    pub fn set_stiff(&mut self, stiff: bool) {
        self.stiff = stiff;
        if !stiff && !self.compiled {
            self.jacobians = None;
        }
    }

    /// The flag of [Self::set_stiff].
    pub fn stiff(&self) -> bool {
        self.stiff
    }

    /// `SetDisabled`: a disabled link gives no load to the solver.
    pub fn set_disabled(&mut self, disabled: bool) {
        self.disabled = disabled;
    }

    /// `SetBroken`: a broken link gives no load to the solver.
    pub fn set_broken(&mut self, broken: bool) {
        self.broken = broken;
    }

    /// `IsActive`: neither disabled nor broken.
    pub fn is_active(&self) -> bool {
        !self.disabled && !self.broken
    }

    /// Give the results of the compiled class where they differ from its documentation. The forward differences of a
    /// stiff link call `ComputeQ`, which writes the points, the length, its rate and the force of the last perturbed
    /// state over the current ones (ChLinkTSDA.cpp, `ComputeJacobians`), and give that state to `CalculateJac`;
    /// `IntLoadLumpedMass_Md` leaves out its factor; and the Jacobians stay after `IsStiff(false)`. By default the
    /// getters give the current state.
    pub fn set_compiled_quirks(&mut self, compiled: bool) {
        self.compiled = compiled;
    }

    /// The flag of [Self::set_compiled_quirks].
    pub fn compiled_quirks(&self) -> bool {
        self.compiled
    }

    /// `RegisterForceFunctor`; None restores the linear law.
    pub fn register_force_functor(&mut self, functor: Option<Arc<dyn TsdaForce>>) {
        self.functor = functor;
    }

    /// `GetForceFunctor`.
    pub fn force_functor(&self) -> Option<&Arc<dyn TsdaForce>> {
        self.functor.as_ref()
    }

    /// `RegisterODE`: takes the initial conditions as states. False, unchanged, for no state or more than
    /// [Self::MAX_STATES], or a value that is not finite.
    pub fn register_ode(&mut self, ode: Arc<dyn TsdaOde>) -> bool {
        let initial = ode.initial_conditions(self);
        self.register_states(initial) && {
            self.ode = Some(ode);
            true
        }
    }

    /// Internal states whose ODE is evaluated by the caller of [Self::samples] and [Self::finish]. The conditions of
    /// [Self::register_ode].
    pub fn register_states(&mut self, initial: Vec<f64>) -> bool {
        let valid = (1..=Self::MAX_STATES).contains(&initial.len())
            && initial.iter().all(|v| v.is_finite());
        if valid {
            self.ode = None;
            self.q.truncate(12);
            self.q.resize(12 + initial.len(), 0.);
            self.states = initial;
            self.jacobians = None;
        }
        valid
    }

    /// `GetNumStates` of the ODE and `GetNumCoordsPosLevel` of the link; zero without an ODE.
    pub fn num_states(&self) -> usize {
        self.states.len()
    }

    /// `GetStates`.
    pub fn states(&self) -> &[f64] {
        &self.states
    }

    /// `SetStates`. False, unchanged, for another number of states or a value that is not finite.
    pub fn set_states(&mut self, states: &[f64]) -> bool {
        let valid = states.len() == self.states.len() && states.iter().all(|v| v.is_finite());
        if valid {
            self.states.copy_from_slice(states);
        }
        valid
    }

    /// `GetRestLength` in metres.
    pub fn rest_length(&self) -> f64 {
        self.rest_length
    }
    /// `GetLength` in metres.
    pub fn length(&self) -> f64 {
        self.length
    }
    /// `GetDeformation` in metres: the length less the rest length.
    pub fn deformation(&self) -> f64 {
        self.length - self.rest_length
    }
    /// `GetVelocity` in m/s.
    pub fn velocity(&self) -> f64 {
        self.length_dt
    }
    /// `GetForce` in N.
    pub fn force(&self) -> f64 {
        self.force
    }
    /// `GetPoint1Rel` and `GetPoint2Rel`: each point in the axes of its body.
    pub fn points_rel(&self) -> [Vec3; 2] {
        self.local
    }
    /// `GetPoint1Abs` and `GetPoint2Abs`: the points in world axes.
    pub fn points_abs(&self) -> [Vec3; 2] {
        self.points
    }
    /// `GetFrame1Rel` and `GetFrame2Rel`: the points with the axes of their bodies.
    pub fn frames_rel(&self) -> [Frame; 2] {
        self.local.map(|p| Frame::new(p, Quat::IDENTITY))
    }
    /// `GetSpringCoefficient` in N/m.
    pub fn spring_coefficient(&self) -> f64 {
        self.k
    }
    /// `GetDampingCoefficient` in N·s/m.
    pub fn damping_coefficient(&self) -> f64 {
        self.r
    }
    /// `GetActuatorForce` in N.
    pub fn actuator_force(&self) -> f64 {
        self.f
    }
    /// The reaction force that `Update` stores, in world axes: the opposite of the force on body 1.
    pub fn reaction_force(&self) -> Vec3 {
        self.reaction
    }
    /// The generalized force `Q` of the last update.
    pub fn generalized_force(&self) -> &[f64] {
        &self.q
    }
    /// The Jacobians `[dQ/dx, dQ/dv]` of the last update of a stiff link, row by row.
    pub fn jacobians(&self) -> Option<[&[f64]; 2]> {
        self.jacobians.as_ref().map(|j| [&j.k[..], &j.r[..]])
    }

    fn sample(&self, time: f64, bodies: &[LockBodyState; 2], states: &[f64]) -> TsdaSample {
        let arms = [0, 1].map(|i| bodies[i].rotation.rotate(self.local[i]));
        let points = [0, 1].map(|i| bodies[i].position + arms[i]);
        let speeds = [0, 1].map(|i| {
            let b = &bodies[i];
            b.velocity + b.rotation.rotate(b.angular_velocity.cross(self.local[i]))
        });
        let (_, length, velocity) = span(points, speeds);
        TsdaSample {
            time,
            rest_length: self.rest_length,
            length,
            velocity,
            states: states.to_vec(),
            points,
        }
    }

    /// The samples at which [Self::finish] needs a force and a right-hand side: the current state, then for a stiff link
    /// the states of the forward differences. None for a body state or a time that is not finite.
    pub fn samples(&self, time: f64, bodies: &[LockBodyState; 2]) -> Option<Vec<TsdaSample>> {
        if !time.is_finite() || !bodies.iter().all(LockBodyState::valid) {
            return None;
        }
        let samples: Vec<_> = perturbed(bodies, &self.states, self.stiff)?
            .iter()
            .map(|(b, y)| self.sample(time, b, y))
            .collect();
        samples
            .iter()
            .all(|s| s.length.is_finite() && s.velocity.is_finite())
            .then_some(samples)
    }

    /// The sample whose states and right-hand side `CalculateJac` takes, among those of [Self::samples]: the
    /// current one, or with the compiled quirks the last one.
    pub fn jacobian_sample(&self, samples: usize) -> usize {
        if self.compiled {
            samples.saturating_sub(1)
        } else {
            0
        }
    }

    /// `ComputeQ` at one state.
    fn load(
        &self,
        bodies: &[LockBodyState; 2],
        sample: &TsdaSample,
        answer: &TsdaResponse,
    ) -> (f64, Vec<f64>) {
        let force = answer.force.unwrap_or(
            self.f - self.k * (sample.length - self.rest_length) - self.r * sample.velocity,
        );
        let (dir, ..) = span(sample.points, [Vec3::ZERO; 2]);
        let mut q = Vec::with_capacity(12 + answer.rhs.len());
        for (i, f) in [dir * force, -(dir * force)].into_iter().enumerate() {
            let arm = sample.points[i] - bodies[i].position;
            let t = bodies[i].rotation.conjugate().rotate(arm.cross(f));
            q.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
        }
        q.extend(&answer.rhs);
        (force, q)
    }

    /// The second half of `Update`: the generalized force and the Jacobians from the answers at the samples of
    /// [Self::samples], in the same order, and optionally the rows of `df/dy` (`CalculateJac`), which replace the forward
    /// differences. None, with the link unchanged, for other counts or a value that is not finite.
    pub fn finish(
        &mut self,
        time: f64,
        bodies: &[LockBodyState; 2],
        answers: &[TsdaResponse],
        ode_jacobian: Option<&[Vec<f64>]>,
    ) -> Option<()> {
        let samples = self.samples(time, bodies)?;
        let n = self.states.len();
        let size = 12 + n;
        if answers.len() != samples.len()
            || answers.iter().any(|a| a.rhs.len() != n)
            || ode_jacobian.is_some_and(|j| j.len() != n || j.iter().any(|r| r.len() != n))
        {
            return None;
        }
        let points = perturbed(bodies, &self.states, self.stiff)?;
        let loads: Vec<_> = (0..samples.len())
            .map(|i| self.load(&points[i].0, &samples[i], &answers[i]))
            .collect();
        let (force, q) = loads[0].clone();
        if !q.iter().all(|v| v.is_finite()) || !force.is_finite() {
            return None;
        }
        let jacobians = if self.stiff {
            let moved: Vec<_> = loads[1..].iter().map(|l| l.1.clone()).collect();
            let mut j = Jacobians::new(&q, &moved)?;
            for (i, line) in ode_jacobian.unwrap_or(&[]).iter().enumerate() {
                let at = (12 + i) * size + 12;
                j.r[at..at + n].copy_from_slice(line);
            }
            if !j.r.iter().all(|v| v.is_finite()) {
                return None;
            }
            Some(j)
        } else if self.compiled {
            self.jacobians.take()
        } else {
            None
        };
        let shown = if self.compiled { samples.len() - 1 } else { 0 };
        let s = &samples[shown];
        self.force = loads[shown].0;
        (self.points, self.length, self.length_dt) = (s.points, s.length, s.velocity);
        self.reaction = -(span(s.points, [Vec3::ZERO; 2]).0 * self.force);
        self.q = q;
        self.jacobians = jacobians;
        Some(())
    }

    /// `ChLinkTSDA::Update(time)` at two body states, with the registered functor and ODE. None, with the link
    /// unchanged, for an input or a result that is not finite, and for states without an ODE
    /// ([Self::register_states]).
    pub fn update(&mut self, time: f64, bodies: &[LockBodyState; 2]) -> Option<()> {
        let samples = self.samples(time, bodies)?;
        if self.ode.is_none() && !self.states.is_empty() {
            return None;
        }
        let answers: Vec<_> = samples
            .iter()
            .map(|s| TsdaResponse {
                force: self.functor.as_ref().map(|f| f.evaluate(s)),
                rhs: self.ode.as_ref().map_or_else(Vec::new, |o| o.rhs(s)),
            })
            .collect();
        let jacobian = self.ode.as_ref().filter(|_| self.stiff).and_then(|o| {
            let at = self.jacobian_sample(samples.len());
            o.jacobian(&samples[at], &answers[0].rhs)
        });
        self.finish(time, bodies, &answers, jacobian.as_deref())
    }

    /// `IntStateGather`: the internal states as speeds (their positions are zero); empty for an inactive link.
    pub fn state_gather(&self) -> &[f64] {
        if self.is_active() {
            &self.states
        } else {
            &[]
        }
    }

    /// `IntStateScatter`: take the internal states, then [Self::update]. An inactive link stays as it is. None, with
    /// the link unchanged, for another number of states or where [Self::update] fails.
    pub fn state_scatter(
        &mut self,
        states: &[f64],
        time: f64,
        bodies: &[LockBodyState; 2],
    ) -> Option<()> {
        if !self.is_active() {
            return Some(());
        }
        let mut next = self.clone();
        next.set_states(states).then_some(())?;
        next.update(time, bodies)?;
        *self = next;
        Some(())
    }

    /// `IntStateGatherAcceleration`: the right-hand side of the ODE at the last update; empty for an inactive link.
    pub fn state_gather_acceleration(&self) -> &[f64] {
        if self.is_active() {
            &self.q[12..]
        } else {
            &[]
        }
    }

    /// `IntLoadResidual_F`: `c Q`, with zeros for a body that is not `active` and for an inactive link.
    pub fn load_residual_f(&self, c: f64, active: [bool; 2]) -> Vec<f64> {
        let on = |i: usize| self.is_active() && active.get(i / 6).copied().unwrap_or(true);
        (0..self.q.len())
            .map(|i| if on(i) { c * self.q[i] } else { 0. })
            .collect()
    }

    /// `IntLoadResidual_Mv`: `c M v` of the internal states, whose mass is one.
    pub fn load_residual_mv(&self, v: &[f64], c: f64) -> Option<Vec<f64>> {
        (v.len() == self.states.len()).then(|| {
            let c = if self.is_active() { c } else { 0. };
            v.iter().map(|x| c * x).collect()
        })
    }

    /// `IntLoadLumpedMass_Md`: `c diag(M)` of the internal states, as ChPhysicsItem.h documents it; the compiled
    /// method adds one for each state whatever `c` is.
    pub fn load_lumped_mass(&self, c: f64) -> Vec<f64> {
        let mass = match (self.is_active(), self.compiled) {
            (false, _) => 0.,
            (true, true) => 1.,
            (true, false) => c,
        };
        vec![mass; self.states.len()]
    }

    /// `LoadKRMMatrices`: `-(Kfactor dQ/dx + Rfactor dQ/dv)`, row by row, over body 1, body 2 and the internal
    /// states. None for a link without Jacobians.
    pub fn load_krm(&self, kfactor: f64, rfactor: f64) -> Option<Vec<f64>> {
        Some(self.jacobians.as_ref()?.load_krm(kfactor, rfactor))
    }

    /// `ArchiveOut`: the members that C++ writes. As there, the functor and the ODE are not saved.
    pub fn write_archive(&self) -> Vec<u8> {
        let mut w = Writer::new(*b"TSDA");
        let ok = (|| {
            for v in self.local.into_iter().chain(self.points) {
                w.vec3(v)?;
            }
            for v in [
                self.rest_length,
                self.length,
                self.length_dt,
                self.k,
                self.r,
                self.f,
            ] {
                w.f64(v)?;
            }
            for v in [
                self.auto_rest_length,
                self.stiff,
                self.disabled,
                self.broken,
                self.compiled,
            ] {
                w.bool(v)?;
            }
            Some(())
        })();
        debug_assert!(ok.is_some());
        w.finish()
    }

    /// `ArchiveIn`. None for a damaged archive.
    pub fn read_archive(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, *b"TSDA")?;
        let mut link = Self::new();
        link.local = [r.vec3()?, r.vec3()?];
        link.points = [r.vec3()?, r.vec3()?];
        for v in [
            &mut link.rest_length,
            &mut link.length,
            &mut link.length_dt,
            &mut link.k,
            &mut link.r,
            &mut link.f,
        ] {
            *v = r.f64()?;
        }
        for v in [
            &mut link.auto_rest_length,
            &mut link.stiff,
            &mut link.disabled,
            &mut link.broken,
            &mut link.compiled,
        ] {
            *v = r.bool()?;
        }
        r.done().then_some(link)
    }
}
