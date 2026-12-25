//! Two-way coupling of a rigid multibody system and SPH.
//!
//! [FsiSystem] is `ChFsiSystemSPH` (`src/chrono_fsi/ChFsiSystem.cpp`,
//! `src/chrono_fsi/sph/ChFsiSystemSPH.cpp`): the explicit SPH step of [crate::sph::run] and the
//! bodies of a [physics::System] advance in turn and exchange solid states and fluid loads once per
//! coupling step through an [Interface] (`ChFsiInterface`). The nodes of the FEA meshes advance
//! outside: the caller hands their states to [FsiSystem::set_nodes] and takes the fluid forces of
//! [FsiSystem::node_forces].
//!
//! [Coupling] is the older explicit coupling of the equal-mass particles of [Fluid]: its
//! boundary markers are attached in body-local coordinates and their reaction forces act at the
//! attachment points, including the associated torque.
use crate::{
    bce::MAX_MARKERS,
    fluid::{self, Fluid, Integrator, Marker},
    math::Vec3,
    physics::{self, Body, System},
    sph::{
        problem::wavetank::FunctionMotor,
        run::{self, BodyState},
    },
};
use crate::{
    fea::contact::surface::ContactSurface, functions::ScalarFunction,
    mbs_yaml::fsi::NodeDirections, timer::Timer,
};
use std::{collections::BTreeMap, rc::Rc};

pub mod benchmark;
pub mod interface;
pub use interface::{
    FeaMesh, FsiBody, FsiBodyState, FsiMesh1D, FsiMesh2D, FsiMeshForce, FsiMeshState, Interface,
    InterfaceKind, NodeState, SolidForces, SolidStates,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidAttachment,
    ClockMismatch,
    Fluid(fluid::Error),
    Rigid(physics::Error),
    /// A failed step of the SPH system ([run::System::step]).
    Sph(run::Error),
    /// A step size or a body list that the coupling refuses.
    InvalidInput,
}

/// Most steps of one phase in one [FsiSystem::step]: a longer coupling step is refused. The C++
/// loop of `AdvanceCFD` and `AdvanceMBS` never ends once `t + h` rounds to `t`.
pub const MAX_SUBSTEPS: usize = 1 << 16;

/// `ChFsiSystem::CouplingScheme`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CouplingScheme {
    /// Both phases advance over the step from the data of the previous exchange (in C++ the
    /// multibody phase runs in a second thread); then the fluid loads go to the bodies and the
    /// body states to the fluid. The default of `ChFsiSystemSPH`.
    Concurrent,
    /// The body states go to the fluid, the fluid advances, its loads go to the bodies and the
    /// bodies advance under them. The default of `ChFsiSystem`.
    Sequential,
}

/// The fluid phase that [FsiSystem] advances: the part of `ChFsiFluidSystem` that
/// `ChFsiSystem` calls. Implemented by the explicit SPH step ([run::System]).
pub trait FluidPhase: Clone {
    /// The number of FSI bodies.
    fn num_bodies(&self) -> usize;
    /// `LoadSolidStates` and `OnExchangeSolidStates` for body `i`; false, unchanged, for an
    /// unknown body or a rejected state.
    fn load_solid_state(&mut self, i: usize, state: BodyState) -> bool;
    /// `DoStepDynamics` by `h` (s); on error the phase is unchanged.
    fn do_step(&mut self, h: f64) -> Result<(), Error>;
    /// `OnExchangeSolidForces` and `StoreSolidForces` for body `i`: the force (N) and the
    /// torque about the body position (N m), both in absolute axes.
    fn solid_load(&self, i: usize) -> Option<(Vec3, Vec3)>;
    /// `SetGravitationalAcceleration` (m/s²); false, unchanged, for a refused vector.
    fn set_gravity(&mut self, gravity: Vec3) -> bool;
    /// `OnAddFeaMesh1D`: an FEA mesh of segments joins the solids. False, unchanged, if the fluid
    /// takes no such mesh.
    fn on_add_fea_mesh_1d(&mut self, _mesh: &FsiMesh1D) -> bool {
        false
    }
    /// `OnAddFeaMesh2D`, as [Self::on_add_fea_mesh_1d] for a mesh of triangles.
    fn on_add_fea_mesh_2d(&mut self, _mesh: &FsiMesh2D) -> bool {
        false
    }
    /// `UseNodeDirections`; false, unchanged, for a refused mode.
    fn use_node_directions(&mut self, _mode: NodeDirections) -> bool {
        true
    }
    /// `LoadSolidStates` for the nodes of all 1-D and 2-D meshes; false, unchanged, for rejected
    /// states.
    fn load_mesh_states(&mut self, meshes_1d: &[FsiMeshState], meshes_2d: &[FsiMeshState]) -> bool {
        meshes_1d.is_empty() && meshes_2d.is_empty()
    }
    /// `StoreSolidForces` for the nodes of all 1-D and 2-D meshes.
    fn mesh_forces(&self) -> (Vec<FsiMeshForce>, Vec<FsiMeshForce>) {
        (Vec::new(), Vec::new())
    }
    /// `GetCurrentStepSize`: the step size (s) that the fluid asks for, None for the fixed step
    /// of the coupling (`GetStepSize`).
    fn current_step_size(&self) -> Option<f64> {
        None
    }
}

impl FluidPhase for run::System {
    fn num_bodies(&self) -> usize {
        run::System::num_bodies(self)
    }

    fn current_step_size(&self) -> Option<f64> {
        run::System::current_step_size(self)
    }

    fn load_solid_state(&mut self, i: usize, state: BodyState) -> bool {
        self.set_body_state(i, state)
    }

    fn do_step(&mut self, h: f64) -> Result<(), Error> {
        self.step(h).map_err(Error::Sph)
    }

    fn solid_load(&self, i: usize) -> Option<(Vec3, Vec3)> {
        self.body_load(i)
    }

    fn set_gravity(&mut self, gravity: Vec3) -> bool {
        run::System::set_gravity(self, gravity)
    }

    fn on_add_fea_mesh_1d(&mut self, mesh: &FsiMesh1D) -> bool {
        self.add_segments(mesh).is_some()
    }

    fn on_add_fea_mesh_2d(&mut self, mesh: &FsiMesh2D) -> bool {
        self.add_triangles(mesh).is_some()
    }

    fn use_node_directions(&mut self, mode: NodeDirections) -> bool {
        run::System::use_node_directions(self, mode)
    }

    fn load_mesh_states(&mut self, meshes_1d: &[FsiMeshState], meshes_2d: &[FsiMeshState]) -> bool {
        self.set_mesh_states(meshes_1d, meshes_2d)
    }

    fn mesh_forces(&self) -> (Vec<FsiMeshForce>, Vec<FsiMeshForce>) {
        run::System::mesh_forces(self)
    }
}

/// The stub fluid of the coupling reference (`src/tests/rust/fsi-coupling.sh`), a
/// `ChFsiFluidSystem` whose `OnDoStepDynamics` computes, from the last body states that it
/// received and with the fluid clock `t` at the end of the step, the force
/// `-(k r + c v + m_a a)(1 + t)` (N) and the torque `-(k_r w + m_r alpha) + t r x axis` (N m) of
/// each body, `r = position - anchor`, all in absolute axes. It checks which body state each
/// fluid step sees and which load each multibody step applies, independently of SPH. Node `j` of
/// mesh `m` (`src/tests/rust/fsi-interface.sh`) gets the force `-(4 pos + 0.3 v + 0.01 a)(1 + t) +
/// 0.5 (m + 1) dir + (0, 0, 0.1 j)` (N).
#[derive(Clone, Debug, PartialEq)]
pub struct SpringFluid {
    states: Vec<BodyState>,
    loads: Vec<(Vec3, Vec3)>,
    anchors: Vec<Vec3>,
    /// k (N/m), c (N s/m), m_a (kg), k_r (N m s), m_r (N m s^2).
    gains: [f64; 5],
    axis: Vec3,
    time: f64,
    frames: usize,
    gravity: Vec3,
    /// The states and forces of the 1-D and of the 2-D meshes.
    meshes: [Vec<FsiMeshState>; 2],
    mesh_forces: [Vec<FsiMeshForce>; 2],
}

impl SpringFluid {
    /// One body per anchor (m); None for a non-finite anchor, gain or axis.
    pub fn new(anchors: Vec<Vec3>, gains: [f64; 5], axis: Vec3) -> Option<Self> {
        if !(anchors.iter().all(|a| a.is_finite())
            && gains.iter().all(|g| g.is_finite())
            && axis.is_finite())
        {
            return None;
        }
        Some(Self {
            states: vec![BodyState::default(); anchors.len()],
            loads: vec![(Vec3::ZERO, Vec3::ZERO); anchors.len()],
            anchors,
            gains,
            axis,
            time: 0.,
            frames: 0,
            gravity: Vec3::ZERO,
            meshes: Default::default(),
            mesh_forces: Default::default(),
        })
    }

    fn add_mesh(&mut self, list: usize, nodes: usize) -> bool {
        self.meshes[list].push(FsiMeshState::default());
        self.mesh_forces[list].push(FsiMeshForce {
            force: vec![Vec3::ZERO; nodes],
        });
        true
    }

    /// The fluid clock (s) and the number of fluid steps.
    pub fn clock(&self) -> (f64, usize) {
        (self.time, self.frames)
    }

    /// The gravity that the coupling last handed to the stub (m/s²); the stub load ignores it.
    pub fn gravity(&self) -> Vec3 {
        self.gravity
    }
}

impl FluidPhase for SpringFluid {
    fn num_bodies(&self) -> usize {
        self.states.len()
    }

    fn load_solid_state(&mut self, i: usize, state: BodyState) -> bool {
        match self.states.get_mut(i) {
            Some(s) => {
                *s = state;
                true
            }
            None => false,
        }
    }

    fn do_step(&mut self, h: f64) -> Result<(), Error> {
        let t = self.time + h;
        let [k, c, ma, kr, mr] = self.gains;
        for ((s, load), anchor) in self.states.iter().zip(&mut self.loads).zip(&self.anchors) {
            // The fluid holds the angular quantities in body axes; the stub reads them in
            // absolute axes, as FsiBodyState holds them.
            let w = s.orientation.rotate(s.angular_velocity);
            let alpha = s.orientation.rotate(s.angular_acceleration);
            let r = s.position - *anchor;
            *load = (
                -(r * k + s.velocity * c + s.acceleration * ma) * (1. + t),
                -(w * kr + alpha * mr) + r.cross(self.axis) * t,
            );
        }
        for (states, forces) in self.meshes.iter().zip(&mut self.mesh_forces) {
            for (m, (s, f)) in states.iter().zip(forces).enumerate() {
                for (j, f) in f.force.iter_mut().enumerate() {
                    let dir = s.dir.get(j).copied().unwrap_or_default();
                    *f = -(s.pos[j] * 4. + s.vel[j] * 0.3 + s.acc[j] * 0.01) * (1. + t)
                        + dir * (0.5 * (m as f64 + 1.))
                        + Vec3::new(0., 0., 0.1 * j as f64);
                }
            }
        }
        self.time += h;
        self.frames += 1;
        Ok(())
    }

    fn solid_load(&self, i: usize) -> Option<(Vec3, Vec3)> {
        self.loads.get(i).copied()
    }

    fn on_add_fea_mesh_1d(&mut self, mesh: &FsiMesh1D) -> bool {
        self.add_mesh(0, mesh.nodes().len())
    }

    fn on_add_fea_mesh_2d(&mut self, mesh: &FsiMesh2D) -> bool {
        self.add_mesh(1, mesh.nodes().len())
    }

    fn load_mesh_states(&mut self, meshes_1d: &[FsiMeshState], meshes_2d: &[FsiMeshState]) -> bool {
        let new = [meshes_1d, meshes_2d];
        let ok = new.iter().zip(&self.mesh_forces).all(|(states, forces)| {
            states.len() == forces.len()
                && states.iter().zip(forces).all(|(s, f)| {
                    let n = f.force.len();
                    s.pos.len() == n && s.vel.len() == n && s.acc.len() == n
                })
        });
        if ok {
            self.meshes = new.map(<[_]>::to_vec);
        }
        ok
    }

    fn mesh_forces(&self) -> (Vec<FsiMeshForce>, Vec<FsiMeshForce>) {
        let [one, two] = &self.mesh_forces;
        (one.clone(), two.clone())
    }

    fn set_gravity(&mut self, gravity: Vec3) -> bool {
        let ok = gravity.is_finite();
        if ok {
            self.gravity = gravity;
        }
        ok
    }
}

/// `ChFsiSystem::SetFrameAcceleration`: the unit direction and the acceleration `a(t)` (m/s²) of
/// a non-inertial frame. Before each coupling step at time `t` the coupling hands both systems the
/// gravity `g - a(t) direction` (`ApplyFrameAcceleration`), where `g` is the gravity set with
/// [FsiSystem::set_gravity] or else the multibody gravity at the first step.
#[derive(Clone)]
pub struct FrameAcceleration {
    direction: Vec3,
    acceleration: Rc<dyn ScalarFunction>,
}

impl FrameAcceleration {
    /// None for a zero or non-finite direction (the C++ asserts a positive length).
    pub fn new(direction: Vec3, acceleration: Rc<dyn ScalarFunction>) -> Option<Self> {
        let length = direction.norm();
        (direction.is_finite() && length > 0.).then(|| Self {
            direction: direction * (1. / length),
            acceleration,
        })
    }

    /// The unit direction.
    pub fn direction(&self) -> Vec3 {
        self.direction
    }

    /// The frame acceleration at time `t` (s), m/s².
    pub fn value(&self, t: f64) -> f64 {
        self.acceleration.value(t)
    }
}

impl std::fmt::Debug for FrameAcceleration {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FrameAcceleration")
            .field("direction", &self.direction)
            .finish_non_exhaustive()
    }
}

impl PartialEq for FrameAcceleration {
    fn eq(&self, other: &Self) -> bool {
        self.direction == other.direction && Rc::ptr_eq(&self.acceleration, &other.acceleration)
    }
}

/// `ChFsiSystem::MBDCallback`: `Advance(step, threshold)` replaces the multibody phase of a
/// coupling step (`AdvanceMBS`), for a multibody system that another solver advances. It gets
/// the multibody system, the coupling step and the threshold `1e-6` times the multibody step
/// (s); an error refuses the coupling step with both systems unchanged.
pub type MbdAdvance = dyn Fn(&mut System, f64, f64) -> Result<(), Error>;

/// The wall-clock measurements of the last coupling step (s), all zero unless
/// [FsiSystem::set_clock] gave a clock. `step` (`GetTimerStep`) spans both phases, and with
/// SEQUENTIAL also the exchanges; `cfd` and `mbd` (`GetTimerCFD`, `GetTimerMBD`, the
/// `GetTimerStep` of each system) span the last sub-step of that phase, or with an
/// [MbdAdvance] the whole callback; `fsi` (`GetTimerFSI`) sums the exchanges.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Timers {
    pub step: f64,
    pub cfd: f64,
    pub mbd: f64,
    pub fsi: f64,
}

/// `ChFsiSystemSPH`: a fluid phase, by default the explicit SPH step, and the multibody bodies
/// that it couples. Body `i` of the fluid (in the order of [run::System::add_body]) is the body
/// `bodies[i]` of the [physics::System], whose markers sit in its center-of-mass frame. Units
/// are SI.
#[derive(Clone)]
pub struct FsiSystem<F: FluidPhase = run::System> {
    fluid: F,
    verbose: bool,
    /// `m_gravity` once set (`m_gravity_set`).
    gravity: Option<Vec3>,
    frame: Option<FrameAcceleration>,
    mbd: Option<Rc<MbdAdvance>>,
    clock: Option<fn() -> u64>,
    timers: Timers,
    rtf: f64,
    ratio_mbd: f64,
    /// The RTF of the last fluid and multibody sub-steps (`GetRtfCFD`, `GetRtfMBD`).
    phase_rtf: (f64, f64),
    /// `compiled_quirks`: the first multibody sub-step of a coupling step takes the gravity of
    /// the previous coupling step, as the compiled ChFsiSystem does.
    compiled_quirks: bool,
    /// The gravity of the last multibody sub-step (m/s²): the force that `ChBody::UpdateForces`
    /// caches at the `ChSystem::Update` that ends each step; None before the first step.
    cached_gravity: Option<Vec3>,
    /// `m_fsi_interface`: the FSI bodies and meshes.
    interface: Interface,
    /// The node table of the FEA meshes.
    nodes: Vec<NodeState>,
    /// The position and angle motors of `system` that follow a function of time.
    motors: Vec<FunctionMotor>,
    scheme: CouplingScheme,
    step_cfd: f64,
    step_mbd: f64,
    time: f64,
}

impl<F: FluidPhase + std::fmt::Debug> std::fmt::Debug for FsiSystem<F> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FsiSystem")
            .field("fluid", &self.fluid)
            .field("interface", &self.interface)
            .field("scheme", &self.scheme)
            .field("step_cfd", &self.step_cfd)
            .field("step_mbd", &self.step_mbd)
            .field("time", &self.time)
            .field("frame", &self.frame)
            .finish_non_exhaustive()
    }
}

impl<F: FluidPhase + PartialEq> PartialEq for FsiSystem<F> {
    /// Equal states; a callback compares by identity.
    fn eq(&self, o: &Self) -> bool {
        let same_mbd = match (&self.mbd, &o.mbd) {
            (None, None) => true,
            (Some(a), Some(b)) => Rc::ptr_eq(a, b),
            _ => false,
        };
        self.fluid == o.fluid
            && self.interface == o.interface
            && self.nodes == o.nodes
            && self.motors == o.motors
            && self.scheme == o.scheme
            && self.step_cfd == o.step_cfd
            && self.step_mbd == o.step_mbd
            && self.time == o.time
            && self.verbose == o.verbose
            && self.gravity == o.gravity
            && self.frame == o.frame
            && same_mbd
            && self.clock.is_some() == o.clock.is_some()
            && self.timers == o.timers
            && self.rtf.to_bits() == o.rtf.to_bits()
            && self.ratio_mbd.to_bits() == o.ratio_mbd.to_bits()
            && self.phase_rtf == o.phase_rtf
            && self.compiled_quirks == o.compiled_quirks
            && self.cached_gravity == o.cached_gravity
    }
}

impl<F: FluidPhase> FsiSystem<F> {
    /// `ChFsiSystem::Initialize`: the multibody step defaults to the fluid step `step_cfd` (s),
    /// each body gets the force accumulator of its fluid loads, and the fluid takes the initial
    /// body states. The coupling scheme is [CouplingScheme::Concurrent], as `ChFsiSystemSPH`
    /// sets it. Fails, with `system` unchanged, for a non-positive step, a body count other
    /// than the fluid's, an unknown body or a body without a free accumulator slot.
    pub fn new(
        mut fluid: F,
        system: &mut System,
        bodies: &[usize],
        step_cfd: f64,
    ) -> Result<Self, Error> {
        let free = |id: usize| {
            system
                .body(id)
                .is_some_and(|b| b.accumulator_count() < Body::MAX_ACCUMULATORS)
        };
        if !(step_cfd.is_finite() && step_cfd > 0.)
            || bodies.len() != fluid.num_bodies()
            || !bodies.iter().all(|&id| free(id))
        {
            return Err(Error::InvalidInput);
        }
        for (i, &id) in bodies.iter().enumerate() {
            let b = system.body(id).ok_or(Error::InvalidInput)?;
            if !fluid.load_solid_state(i, (&FsiBodyState::from(b)).into()) {
                return Err(Error::InvalidInput);
            }
        }
        let mut work = system.clone();
        let mut interface = Interface::new(InterfaceKind::Sph);
        for &id in bodies {
            interface.add_rigid_body(&mut work, id, None)?;
        }
        *system = work;
        Ok(Self {
            fluid,
            verbose: true,
            gravity: None,
            frame: None,
            mbd: None,
            clock: None,
            timers: Timers::default(),
            rtf: -1.,
            ratio_mbd: -1.,
            phase_rtf: (0., 0.),
            compiled_quirks: false,
            cached_gravity: None,
            interface,
            nodes: Vec::new(),
            motors: Vec::new(),
            scheme: CouplingScheme::Concurrent,
            step_cfd,
            step_mbd: step_cfd,
            time: 0.,
        })
    }

    /// Let the position or angle motor of `system` follow its function of time from now on: it is
    /// commanded before every multibody sub-step, or once before an [MbdAdvance]. False, with
    /// nothing changed, for a joint that is not such a motor, a motor added before or a function
    /// value that the motor cannot take.
    pub fn add_motor(&mut self, system: &System, motor: FunctionMotor) -> bool {
        let ok = self.motors.iter().all(|m| m.drive != motor.drive)
            && motor.command(&mut system.clone());
        if ok {
            self.motors.push(motor);
        }
        ok
    }

    /// `SetCouplingScheme`.
    pub fn set_coupling_scheme(&mut self, scheme: CouplingScheme) {
        self.scheme = scheme;
    }

    pub fn coupling_scheme(&self) -> CouplingScheme {
        self.scheme
    }

    /// `SetStepSizeCFD` after construction (s): the fixed fluid step of the following coupling
    /// steps (the variable step of the fluid, if on, still takes precedence). False, with the step
    /// unchanged, for a step that is not positive.
    pub fn set_step_size_cfd(&mut self, step: f64) -> bool {
        let ok = step.is_finite() && step > 0.;
        if ok {
            self.step_cfd = step;
        }
        ok
    }

    /// `SetStepsizeMBD` (s). False, with the step unchanged, for a step that is not positive.
    pub fn set_step_size_mbd(&mut self, step: f64) -> bool {
        let ok = step.is_finite() && step > 0.;
        if ok {
            self.step_mbd = step;
        }
        ok
    }

    /// The fluid and multibody steps (s).
    pub fn step_sizes(&self) -> (f64, f64) {
        (self.step_cfd, self.step_mbd)
    }

    pub fn fluid(&self) -> &F {
        &self.fluid
    }

    /// `GetFluidSystem` for changes between coupling steps.
    pub fn fluid_mut(&mut self) -> &mut F {
        &mut self.fluid
    }

    /// `AttachFluidSystem`: replace the fluid phase, which must hold the same number of FSI
    /// bodies and no FEA mesh; it takes the FEA meshes and the current solid states. False, unchanged,
    /// otherwise.
    pub fn attach_fluid_system(&mut self, mut fluid: F, system: &System) -> bool {
        let i = &self.interface;
        if fluid.num_bodies() != i.num_bodies()
            || !fluid.use_node_directions(i.node_directions())
            || !i.meshes_1d().iter().all(|m| fluid.on_add_fea_mesh_1d(m))
            || !i.meshes_2d().iter().all(|m| fluid.on_add_fea_mesh_2d(m))
            || load_states(i, &self.nodes, &mut fluid, system).is_err()
        {
            return false;
        }
        self.fluid = fluid;
        true
    }

    /// `AttachMultibodySystem`: couple the fluid with the bodies `bodies` of another multibody
    /// system from the next step on, one per FSI body and in their order. Each gets the force
    /// accumulator of its fluid loads and the fluid takes its state; the step sizes, the gravity
    /// of the new system and the time stay. The caller hands this system to [Self::step]. False,
    /// both unchanged, for another body count, an unknown or repeated body or one without a free
    /// accumulator slot.
    pub fn attach_multibody_system(&mut self, system: &mut System, bodies: &[usize]) -> bool {
        let repeated = (1..bodies.len()).any(|i| bodies[..i].contains(&bodies[i]));
        let fluid = self.fluid.clone();
        let Ok(new) = (if repeated {
            Err(Error::InvalidInput)
        } else {
            Self::new(fluid, system, bodies, self.step_cfd)
        }) else {
            return false;
        };
        self.fluid = new.fluid;
        self.interface.take_bodies(new.interface);
        self.cached_gravity = None;
        true
    }

    /// `compiled_quirks` (default false). The documented coupling hands every multibody sub-step
    /// of a coupling step the gravity of that step (`ApplyFrameAcceleration`,
    /// `SetGravitationalAcceleration`). The compiled C++ gives the first sub-step of each
    /// coupling step after the first the gravity of the previous one: `ChBody::UpdateForces`
    /// caches the gravity force at the `ChSystem::Update` that ends every `DoStepDynamics`
    /// (ChBody.cpp:550), and `ChSystem::SetGravitationalAcceleration` does not refresh it. With
    /// the quirk the built-in sub-steps reproduce that delay; an [MbdAdvance] callback steps the
    /// system itself and is not affected.
    /// The option also keeps the defects of the [interface].
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
        self.interface.set_compiled_quirks(on);
    }

    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// `SetVerbose` of the system, its fluid and its interface (default true). The port prints
    /// nothing: [Interface::summary] gives the text of the C++.
    pub fn set_verbose(&mut self, verbose: bool) {
        self.verbose = verbose;
        self.interface.set_verbose(verbose);
    }

    pub fn verbose(&self) -> bool {
        self.verbose
    }

    /// `SetGravitationalAcceleration` (m/s²): the gravity of both the fluid and the multibody
    /// system, and the base gravity of a frame acceleration. False, both unchanged, for a vector
    /// that either refuses.
    pub fn set_gravity(&mut self, system: &mut System, gravity: Vec3) -> bool {
        let mut fluid = self.fluid.clone();
        if !(gravity.is_finite() && fluid.set_gravity(gravity)) {
            return false;
        }
        self.fluid = fluid;
        system.gravity = gravity;
        self.gravity = Some(gravity);
        true
    }

    /// The base gravity once set (m/s²), by [Self::set_gravity] or at the first step with a frame
    /// acceleration.
    pub fn gravity(&self) -> Option<Vec3> {
        self.gravity
    }

    /// `SetFrameAcceleration`, or none.
    pub fn set_frame_acceleration(&mut self, frame: Option<FrameAcceleration>) {
        self.frame = frame;
    }

    pub fn frame_acceleration(&self) -> Option<&FrameAcceleration> {
        self.frame.as_ref()
    }

    /// `RegisterMBDCallback`, or none to step the multibody system itself.
    pub fn set_mbd_callback(&mut self, advance: Option<Rc<MbdAdvance>>) {
        self.mbd = advance;
    }

    /// The wall clock of the timers in nanoseconds (`ChTimer`), or none: then the timers stay
    /// zero and the real-time factors keep their values.
    pub fn set_clock(&mut self, clock: Option<fn() -> u64>) {
        self.clock = clock;
    }

    /// The timers of the last coupling step.
    pub fn timers(&self) -> Timers {
        self.timers
    }

    /// `GetRtf`: the step timer over the step, -1 before the first timed step.
    pub fn rtf(&self) -> f64 {
        self.rtf
    }

    /// `SetRtf`.
    pub fn set_rtf(&mut self, rtf: f64) {
        self.rtf = rtf;
    }

    /// `GetRatioMBD`: the multibody timer over the fluid timer, -1 before a timed step.
    pub fn ratio_mbd(&self) -> f64 {
        self.ratio_mbd
    }

    /// `GetRtfCFD` and `GetRtfMBD`: the RTF that each system computes for its last sub-step,
    /// its timer over that sub-step (with an [MbdAdvance], the callback over the coupling step);
    /// 0 before a timed step.
    pub fn rtf_phases(&self) -> (f64, f64) {
        self.phase_rtf
    }

    fn now(&self) -> u64 {
        self.clock.map_or(0, |c| c())
    }

    fn elapsed(&self, start: u64) -> f64 {
        let mut t = Timer::default();
        t.start_at(start, true);
        let end = self.now().max(start);
        t.stop_at(end);
        t.read_at(end).map_or(0., |r| r.seconds)
    }

    // ApplyFrameAcceleration: the base gravity minus the frame acceleration at `time`.
    fn apply_frame_acceleration(&mut self, system: &mut System, time: f64) -> Result<(), Error> {
        let Some(frame) = &self.frame else {
            return Ok(());
        };
        let base = *self.gravity.get_or_insert(system.gravity);
        let gravity = base - frame.direction * frame.value(time);
        if !(gravity.is_finite() && self.fluid.set_gravity(gravity)) {
            return Err(Error::InvalidInput);
        }
        system.gravity = gravity;
        Ok(())
    }

    /// The multibody index of each FSI body.
    pub fn bodies(&self) -> impl Iterator<Item = usize> + '_ {
        self.interface.bodies().iter().map(|b| b.body)
    }

    /// The number of the FSI body with multibody index `body`: `IsFsiSolid` is whether there is one.
    pub fn fsi_body(&self, body: usize) -> Option<usize> {
        self.bodies().position(|id| id == body)
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    /// `GetFsiBodyForce` and `GetFsiBodyTorque`: the force (N) and the torque about the center
    /// of mass (N m, absolute axes) of FSI body `i` at the last exchange, zero before it.
    pub fn body_load(&self, i: usize) -> Option<(Vec3, Vec3)> {
        self.interface.body_load(i).map(|l| (l.force, l.torque))
    }

    /// `GetFsiInterface`.
    pub fn interface(&self) -> &Interface {
        &self.interface
    }

    /// `ChFsiInterface::LoadSolidForces` between coupling steps: [Interface::load_solid_forces].
    pub fn load_solid_forces(
        &mut self,
        system: &mut System,
        forces: &SolidForces,
    ) -> Result<(), Error> {
        self.interface.load_solid_forces(system, forces)
    }

    /// The choice of `use_generic_interface` in the constructor of `ChFsiSystemSPH`
    /// (default [InterfaceKind::Sph]).
    pub fn set_interface_kind(&mut self, kind: InterfaceKind) {
        self.interface.set_kind(kind);
    }

    /// `AddFeaMesh1D`: couple the segments with xyz nodes of `surface`, whose node table is the one of
    /// all meshes of this coupling. The first mesh sets the node states from the table (position and
    /// velocity; [Self::set_nodes] gives the accelerations). Returns the index of the mesh, None
    /// without such a segment. Fails, unchanged, for a table of another length or a mesh or state
    /// that the fluid refuses.
    pub fn add_fea_mesh_1d(
        &mut self,
        system: &System,
        surface: &ContactSurface,
    ) -> Result<Option<usize>, Error> {
        self.add_mesh(system, surface, |fluid, i| {
            let id = i.add_fea_mesh_1d(surface)?;
            Some((id, fluid.on_add_fea_mesh_1d(&i.meshes_1d()[id])))
        })
    }

    /// `AddFeaMesh2D`: as [Self::add_fea_mesh_1d] for the triangles with xyz nodes.
    pub fn add_fea_mesh_2d(
        &mut self,
        system: &System,
        surface: &ContactSurface,
    ) -> Result<Option<usize>, Error> {
        self.add_mesh(system, surface, |fluid, i| {
            let id = i.add_fea_mesh_2d(surface)?;
            Some((id, fluid.on_add_fea_mesh_2d(&i.meshes_2d()[id])))
        })
    }

    fn add_mesh(
        &mut self,
        system: &System,
        surface: &ContactSurface,
        add: impl FnOnce(&mut F, &mut Interface) -> Option<(usize, bool)>,
    ) -> Result<Option<usize>, Error> {
        let (mut fluid, mut interface) = (self.fluid.clone(), self.interface.clone());
        let Some((id, taken)) = add(&mut fluid, &mut interface) else {
            return Ok(None);
        };
        let nodes = if self.nodes.is_empty() {
            surface.nodes().iter().map(NodeState::from).collect()
        } else {
            self.nodes.clone()
        };
        if !taken || nodes.len() != surface.nodes().len() {
            return Err(Error::InvalidInput);
        }
        load_states(&interface, &nodes, &mut fluid, system)?;
        (self.fluid, self.interface, self.nodes) = (fluid, interface, nodes);
        Ok(Some(id))
    }

    /// `UseNodeDirections` (default [NodeDirections::None]); the fluid takes the solid states with
    /// the new directions. Fails, unchanged, for a mesh whose element directions cancel at a node.
    pub fn use_node_directions(
        &mut self,
        system: &System,
        mode: NodeDirections,
    ) -> Result<(), Error> {
        let (mut fluid, mut interface) = (self.fluid.clone(), self.interface.clone());
        interface.use_node_directions(mode);
        if !fluid.use_node_directions(mode) {
            return Err(Error::InvalidInput);
        }
        load_states(&interface, &self.nodes, &mut fluid, system)?;
        (self.fluid, self.interface) = (fluid, interface);
        Ok(())
    }

    /// The end of `ChFsiSystem::Initialize`: the fluid takes the current solid states, for example
    /// after [Self::set_nodes] before the first step. Fails, unchanged, for rejected states.
    pub fn initialize(&mut self, system: &System) -> Result<(), Error> {
        let mut fluid = self.fluid.clone();
        load_states(&self.interface, &self.nodes, &mut fluid, system)?;
        self.fluid = fluid;
        Ok(())
    }

    /// The states of the node table of the FEA meshes.
    pub fn nodes(&self) -> &[NodeState] {
        &self.nodes
    }

    /// Set the states of the node table for the next exchange. The multibody phase of the C++ also
    /// advances the FEA nodes; here the caller does it under [Self::node_forces]: before
    /// [Self::step] with [CouplingScheme::Concurrent], after it with [CouplingScheme::Sequential].
    /// False, unchanged, for another number of nodes or a state that is not finite.
    pub fn set_nodes(&mut self, nodes: &[NodeState]) -> bool {
        let ok = nodes.len() == self.nodes.len() && nodes.iter().all(NodeState::is_finite);
        if ok {
            self.nodes.copy_from_slice(nodes);
        }
        ok
    }

    /// The fluid force (N) on each node of the table at the last exchange.
    pub fn node_forces(&self) -> Vec<Vec3> {
        let none = || vec![Vec3::ZERO; self.nodes.len()];
        self.interface
            .node_forces(self.nodes.len())
            .unwrap_or_else(none)
    }

    /// `ChFsiSystem::DoStepDynamics`: advance both phases by `step` (s) with the coupling scheme.
    /// The fluid advances in steps of the fluid step size and the multibody system in steps of
    /// its own, each cut at the end of the coupling step and stopped once less than 1e-6 of its
    /// step size remains (`AdvanceCFD`, `AdvanceMBS`). A step of more than [MAX_SUBSTEPS] steps
    /// of either phase is refused. On error both systems are unchanged.
    pub fn step(&mut self, system: &mut System, step: f64) -> Result<(), Error> {
        let mut staged = self.begin_step(system, step)?;
        while staged.advance()? {}
        staged.finish(self, system);
        Ok(())
    }

    /// Start [Self::step] as a [StagedStep], which runs one sub-step or exchange at a time: a
    /// caller whose clock cannot be read during a call reads it between the stages. This system
    /// and `system` stay as they are until [StagedStep::finish].
    pub fn begin_step(&self, system: &System, step: f64) -> Result<StagedStep<F>, Error> {
        let most = MAX_SUBSTEPS as f64;
        if !(step.is_finite()
            && step > 0.
            && step / self.step_cfd.max(1e-6) <= most
            && step / self.step_mbd <= most)
        {
            return Err(Error::InvalidInput);
        }
        let mut work = self.clone();
        let mut system = system.clone();
        work.apply_frame_acceleration(&mut system, self.time)?;
        Ok(StagedStep {
            start: work.now(),
            stages: match work.scheme {
                CouplingScheme::Concurrent => {
                    &[Stage::Mbs, Stage::Cfd, Stage::StopTimer, Stage::Exchange]
                }
                CouplingScheme::Sequential => &[
                    Stage::States,
                    Stage::Cfd,
                    Stage::Forces,
                    Stage::Mbs,
                    Stage::StopTimer,
                ],
            },
            work,
            system,
            step,
            t: 0.,
            substeps: 0,
            open: None,
            timers: Timers::default(),
            cfd: (0., 0.),
            mbd: (0., 0.),
        })
    }

    // OnExchangeSolidForces and ChFsiInterface::ExchangeSolidForces.
    fn exchange_forces(&mut self, system: &mut System) -> Result<(), Error> {
        let bodies = (0..self.interface.num_bodies())
            .map(|i| {
                let (force, torque) = self.fluid.solid_load(i)?;
                Some(Load { force, torque })
            })
            .collect::<Option<_>>()
            .ok_or(Error::InvalidInput)?;
        let (meshes_1d, meshes_2d) = self.fluid.mesh_forces();
        let forces = SolidForces {
            bodies,
            meshes_1d,
            meshes_2d,
        };
        self.interface.load_solid_forces(system, &forces)
    }

    // ExchangeSolidStates and OnExchangeSolidStates.
    fn exchange_states(&mut self, system: &System) -> Result<(), Error> {
        load_states(&self.interface, &self.nodes, &mut self.fluid, system)
    }
}

// ChFsiInterface::StoreSolidStates and ChFsiFluidSystem::LoadSolidStates. On error `fluid` may hold
// part of the states.
fn load_states<F: FluidPhase>(
    interface: &Interface,
    nodes: &[NodeState],
    fluid: &mut F,
    system: &System,
) -> Result<(), Error> {
    let mut states = interface.allocate_state_vectors();
    interface.store_solid_states(system, nodes, &mut states)?;
    let bodies = states.bodies.iter().enumerate();
    if bodies
        .into_iter()
        .all(|(i, s)| fluid.load_solid_state(i, s.into()))
        && fluid.load_mesh_states(&states.meshes_1d, &states.meshes_2d)
    {
        Ok(())
    } else {
        Err(Error::InvalidInput)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Stage {
    Mbs,
    Cfd,
    States,
    Forces,
    /// Both exchanges of the CONCURRENT scheme, under one timer.
    Exchange,
    StopTimer,
}

/// A coupling step of [FsiSystem::begin_step] in progress. [Self::advance] runs its next fluid
/// sub-step, multibody sub-step or exchange; the clock of the system is read at both ends of each,
/// the end only at the next call.
#[derive(Clone)]
pub struct StagedStep<F: FluidPhase> {
    work: FsiSystem<F>,
    system: System,
    step: f64,
    start: u64,
    /// The stages left.
    stages: &'static [Stage],
    /// The time (s) and the number of sub-steps of the running phase.
    t: f64,
    substeps: usize,
    /// The stage that runs, its clock reading and its length (s).
    open: Option<(Stage, u64, f64)>,
    timers: Timers,
    /// The timer (s) and the length of the last sub-step of each phase.
    cfd: (f64, f64),
    mbd: (f64, f64),
}

impl<F: FluidPhase> StagedStep<F> {
    /// Run the next sub-step or exchange. False once the coupling step is complete. An error ends
    /// the step; drop it, the systems of [FsiSystem::begin_step] are unchanged.
    pub fn advance(&mut self) -> Result<bool, Error> {
        if let Some((stage, start, h)) = self.open.take() {
            let seconds = self.work.elapsed(start);
            match stage {
                Stage::Cfd => self.cfd = (seconds, h),
                Stage::Mbs => self.mbd = (seconds, h),
                _ => self.timers.fsi += seconds,
            }
        }
        while let Some((&stage, rest)) = self.stages.split_first() {
            let start = match stage {
                Stage::Cfd | Stage::Mbs => {
                    if let Some(open) = self.substep(stage)? {
                        self.open = Some(open);
                        return Ok(true);
                    }
                    (self.t, self.substeps) = (0., 0);
                    self.stages = rest;
                    continue;
                }
                Stage::StopTimer => {
                    self.timers.step = self.work.elapsed(self.start);
                    self.stages = rest;
                    continue;
                }
                _ => self.work.now(),
            };
            if stage != Stage::States {
                self.work.exchange_forces(&mut self.system)?;
            }
            if stage != Stage::Forces {
                self.work.exchange_states(&self.system)?;
            }
            self.stages = rest;
            self.open = Some((stage, start, 0.));
            return Ok(true);
        }
        Ok(false)
    }

    // One pass of the loop of AdvanceCFD or AdvanceMBS, or the callback of AdvanceMBS; None at the
    // end of the phase.
    fn substep(&mut self, stage: Stage) -> Result<Option<(Stage, u64, f64)>, Error> {
        const MIN_STEP: f64 = 1e-6;
        let work = &mut self.work;
        if self.t >= self.step {
            return Ok(None);
        }
        let motors = &work.motors;
        let command = |system: &mut System| {
            let done = motors.iter().all(|m| m.command(system));
            done.then_some(()).ok_or(Error::InvalidInput)
        };
        if let (Stage::Mbs, Some(advance)) = (stage, &work.mbd) {
            command(&mut self.system)?;
            let start = work.now();
            advance(&mut self.system, self.step, 1e-6 * work.step_mbd)?;
            self.t = self.step;
            return Ok(Some((stage, start, self.step)));
        }
        let (size, fixed) = if stage == Stage::Cfd {
            // The variable time step of the fluid (GetCurrentStepSize) or the fixed one.
            let current = work.fluid.current_step_size().unwrap_or(work.step_cfd);
            (current.max(MIN_STEP), work.step_cfd)
        } else {
            (work.step_mbd, work.step_mbd)
        };
        let h = size.min(self.step - self.t);
        if h <= 1e-6 * fixed {
            return Ok(None);
        }
        self.substeps += 1;
        if !h.is_finite() || self.substeps > MAX_SUBSTEPS {
            return Err(Error::InvalidInput);
        }
        let start;
        if stage == Stage::Cfd {
            start = work.now();
            work.fluid.do_step(h)?;
        } else {
            // compiled_quirks: the first sub-step keeps the gravity cached by the last step.
            let gravity = self.system.gravity;
            if let (true, true, Some(g)) = (work.compiled_quirks, self.t == 0., work.cached_gravity)
            {
                self.system.gravity = g;
            }
            command(&mut self.system)?;
            start = work.now();
            self.system.step(h).map_err(Error::Rigid)?;
            self.system.gravity = gravity;
            work.cached_gravity = Some(gravity);
        }
        self.t += h;
        Ok(Some((stage, start, h)))
    }

    /// Hand the completed step to the systems of [FsiSystem::begin_step]. False, both unchanged,
    /// before [Self::advance] has returned false.
    pub fn finish(mut self, fsi: &mut FsiSystem<F>, system: &mut System) -> bool {
        if !self.stages.is_empty() || self.open.is_some() {
            return false;
        }
        let work = &mut self.work;
        if work.clock.is_some() {
            let rtf = |(timer, h): (f64, f64)| if h > 0. { timer / h } else { 0. };
            (self.timers.cfd, self.timers.mbd) = (self.cfd.0, self.mbd.0);
            work.timers = self.timers;
            work.phase_rtf = (rtf(self.cfd), rtf(self.mbd));
            work.rtf = self.timers.step / self.step;
            if self.timers.cfd > 0. {
                work.ratio_mbd = self.timers.mbd / self.timers.cfd;
            }
        }
        work.time += self.step;
        *fsi = self.work;
        *system = self.system;
        true
    }
}

/// `FsiBodyForce`: a fluid load on a body in absolute axes.
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct Load {
    /// Force (N) and torque (N m).
    pub force: Vec3,
    pub torque: Vec3,
}

#[derive(Clone, Debug, Default)]
struct Boundary {
    points: Vec<Vec3>,
    acceleration: Vec3,
    angular_acceleration: Vec3,
    load: Load,
}

#[derive(Clone, Debug, Default)]
pub struct Coupling {
    boundaries: BTreeMap<usize, Boundary>,
    markers: Vec<Marker>,
    arms: Vec<Vec3>,
}

impl Coupling {
    /// Use a fixed body to model a stationary wall. Points must be finite.
    /// All bodies together hold at most [MAX_MARKERS] markers.
    pub fn attach(&mut self, system: &System, id: usize, points: &[Vec3]) -> Result<(), Error> {
        let held: usize = self.boundaries.values().map(|b| b.points.len()).sum();
        if system.body(id).is_none()
            || points.is_empty()
            || points.len() > MAX_MARKERS - held
            || points.iter().any(|p| !p.is_finite())
        {
            return Err(Error::InvalidAttachment);
        }
        let mut new = None;
        let list = match self.boundaries.get_mut(&id) {
            Some(boundary) => &mut boundary.points,
            None => &mut new.insert(Boundary::default()).points,
        };
        list.try_reserve(points.len())
            .map_err(|_| Error::InvalidAttachment)?;
        list.extend_from_slice(points);
        if let Some(boundary) = new {
            self.boundaries.insert(id, boundary);
        }
        Ok(())
    }

    /// Resultant world-space fluid force and torque about the body center
    /// during the most recent successful step. Initially zero.
    pub fn load(&self, id: usize) -> Option<Load> {
        self.boundaries.get(&id).map(|b| b.load)
    }

    /// Use previous-step accelerations for the Adami pressure extrapolation.
    /// Integrate fluid and rigid bodies on a common clock, rolling both back
    /// if either update fails. Keep the same systems attached between calls.
    pub fn step(&mut self, fluid: &mut Fluid, system: &mut System, dt: f64) -> Result<(), Error> {
        self.advance(fluid, system, dt, false, Integrator::Midpoint)
            .map(|_| ())
    }

    /// Recompute particle densities and pressures using the attached
    /// boundary markers. Neither clock advances.
    pub fn reinitialize_density(
        &mut self,
        fluid: &mut Fluid,
        system: &System,
        method: fluid::DensityMethod,
    ) -> Result<usize, Error> {
        self.prepare(fluid, system)?;
        fluid
            .reinitialize_density_with_markers(method, &self.markers)
            .map_err(Error::Fluid)
    }

    /// Evaluate particle diagnostics with the current boundary kinematics.
    /// The last accepted interface loads are unchanged.
    pub fn fluid_diagnostics(
        &mut self,
        fluid: &mut Fluid,
        system: &System,
        spacing: f64,
        threshold: f64,
    ) -> Result<Vec<fluid::Diagnostic>, Error> {
        self.prepare(fluid, system)?;
        fluid
            .diagnostics_with_markers(spacing, threshold, &self.markers)
            .map_err(Error::Fluid)
    }

    /// Estimate the fluid limits with the current moving boundary markers.
    /// This does not advance either system or bound the rigid system's step.
    pub fn fluid_time_step_limits(
        &mut self,
        fluid: &mut Fluid,
        system: &System,
    ) -> Result<fluid::StepLimits, Error> {
        self.prepare(fluid, system)?;
        fluid
            .time_step_limits_with_markers(&self.markers)
            .map_err(Error::Fluid)
    }

    /// Advance both systems by the recommended fluid step capped at `max_dt`.
    /// Choose the cap to respect the rigid system's stability requirements.
    /// Returns the accepted duration, with the same rollback as [Self::step].
    pub fn step_adaptive(
        &mut self,
        fluid: &mut Fluid,
        system: &mut System,
        max_dt: f64,
    ) -> Result<f64, Error> {
        self.advance(fluid, system, max_dt, true, Integrator::Midpoint)
    }

    /// Like [Self::step], using the symplectic integrator for the fluid.
    pub fn step_symplectic(
        &mut self,
        fluid: &mut Fluid,
        system: &mut System,
        dt: f64,
    ) -> Result<(), Error> {
        self.advance(fluid, system, dt, false, Integrator::Symplectic)
            .map(|_| ())
    }

    /// Like [Self::step_adaptive], using the symplectic fluid integrator.
    /// Both systems advance by the returned duration or remain unchanged.
    pub fn step_symplectic_adaptive(
        &mut self,
        fluid: &mut Fluid,
        system: &mut System,
        max_dt: f64,
    ) -> Result<f64, Error> {
        self.advance(fluid, system, max_dt, true, Integrator::Symplectic)
    }

    fn prepare(&mut self, fluid: &Fluid, system: &System) -> Result<Vec<(Vec3, Vec3)>, Error> {
        if fluid.time() != system.time() {
            return Err(Error::ClockMismatch);
        }
        self.markers.clear();
        self.arms.clear();
        let mut motion = Vec::with_capacity(self.boundaries.len());
        for (&id, wall) in &self.boundaries {
            let b = system.body(id).ok_or(Error::InvalidAttachment)?;
            let (v, w) = if b.fixed {
                (Vec3::ZERO, Vec3::ZERO)
            } else {
                (b.velocity, b.angular_velocity)
            };
            motion.push((v, w));
            let q = b.orientation.normalized();
            for p in &wall.points {
                let r = q.rotate(*p);
                let acceleration = if b.fixed {
                    Vec3::ZERO
                } else {
                    wall.acceleration + wall.angular_acceleration.cross(r) + w.cross(w.cross(r))
                };
                // A periodic image can be several box lengths away from
                // the body. Preserve the actual rotated arm for the torque.
                self.arms.push(r);
                self.markers.push(Marker {
                    position: fluid.marker_position(b.position, r),
                    velocity: v + w.cross(r),
                    acceleration,
                });
            }
        }
        Ok(motion)
    }

    fn advance(
        &mut self,
        fluid: &mut Fluid,
        system: &mut System,
        dt: f64,
        adaptive: bool,
        integrator: Integrator,
    ) -> Result<f64, Error> {
        let motion = self.prepare(fluid, system)?;
        let time = fluid.time();
        let (dt, forces) = if adaptive {
            fluid.step_markers_adaptive_with(dt, &self.markers, integrator)
        } else {
            fluid
                .step_markers_with(dt, &self.markers, integrator)
                .map(|forces| (dt, forces))
        }
        .map_err(Error::Fluid)?;
        let mut offset = 0;
        let mut loads = Vec::with_capacity(motion.len());
        for (&id, wall) in &self.boundaries {
            let mut load = Load::default();
            for _ in &wall.points {
                let f = forces[offset];
                load.force += f;
                load.torque += self.arms[offset].cross(f);
                offset += 1;
            }
            loads.push((id, load));
        }
        let result = system.step_with_loads(dt, |bodies| {
            for &(id, load) in &loads {
                bodies[id].apply_force(load.force);
                bodies[id].apply_torque(load.torque);
            }
        });
        if let Err(e) = result {
            fluid.undo_step(time);
            return Err(Error::Rigid(e));
        }
        for ((id, load), (v, w)) in loads.into_iter().zip(motion) {
            let b = system.body(id).unwrap();
            let wall = self.boundaries.get_mut(&id).unwrap();
            wall.acceleration = (b.velocity - v) / dt;
            wall.angular_acceleration = (b.angular_velocity - w) / dt;
            wall.load = load;
        }
        Ok(dt)
    }
}

#[cfg(test)]
mod sph_tests {
    use super::*;
    use crate::math::Quat;
    use crate::sph::problem::{box_side, Grid, ParticleProperties, Problem, Shape, ALL_SIDES};
    use crate::sph::run::{Config, ProblemBody};

    const MASS: f64 = 2.;

    fn config() -> Config {
        let d = crate::mbs_yaml::sph::SphDescription {
            gravity: Vec3::new(0., 0., -9.81),
            ..Default::default()
        };
        let mut sph = d.sph;
        sph.initial_spacing = 0.05;
        sph.d0_multiplier = 1.;
        sph.eos_type = crate::sph::Eos::Tait;
        let d = crate::mbs_yaml::sph::SphDescription { sph, ..d };
        Config::from_description(&d, &props()).unwrap()
    }

    fn props() -> ParticleProperties {
        ParticleProperties {
            density: 1000.,
            viscosity: 1e-3,
            sound_speed: 20.,
            gravity: Vec3::new(0., 0., -9.81),
            zero_height: Some(0.2),
            velocity: None,
            mcc_spacing: None,
            base_pressure: 0.,
        }
    }

    /// A tank of 0.3 x 0.3 x 0.2 m with a sphere of radius 0.06 m at z = 0.1 m, free in the
    /// multibody system (body 0), its orientation turned about z.
    fn setup() -> (FsiSystem, System) {
        let mut p = Problem::new(Grid::Cartesian, 0.05, 2).unwrap();
        p.construct_box(
            Vec3::new(0.3, 0.3, 0.2),
            Vec3::ZERO,
            ALL_SIDES & !box_side::Z_POS,
        )
        .unwrap();
        let q = Quat::from_axis_angle(Vec3::Z, 0.3);
        let state = BodyState {
            position: Vec3::new(0., 0., 0.1),
            orientation: q,
            ..BodyState::default()
        };
        let body = ProblemBody {
            shapes: vec![Shape::Sphere {
                center: Vec3::ZERO,
                radius: 0.06,
            }],
            state,
            check_embedded: true,
        };
        let (fluid, _) = run::System::from_problem(&mut p, config(), &props(), &[body]).unwrap();
        let mut system = System::new(Vec3::new(0., 0., -9.81));
        let mut b = Body::new(MASS, state.position).unwrap();
        b.orientation = q;
        b.inertia = Vec3::splat(0.01);
        system.add_body(b);
        let fsi = FsiSystem::new(fluid, &mut system, &[0], 1e-4).unwrap();
        (fsi, system)
    }

    /// CONCURRENT: the first multibody step runs before any exchange, so the free body falls
    /// under gravity alone while the load of the fluid is already reported; the second step
    /// applies that load. SEQUENTIAL applies the load of the first fluid step in the first
    /// multibody step. Exact up to the rounding of one product (1e-15 m/s).
    #[test]
    fn the_schemes_apply_the_fluid_load_one_step_apart() {
        let dt = 1e-4;
        let (mut fsi, mut system) = setup();
        assert_eq!(fsi.coupling_scheme(), CouplingScheme::Concurrent);
        fsi.step(&mut system, dt).unwrap();
        let v = system.body(0).unwrap().velocity;
        assert!((v.z + 9.81 * dt).abs() < 1e-15, "{v:?}");
        assert!(v.x.abs() < 1e-15 && v.y.abs() < 1e-15);
        let (f, _) = fsi.body_load(0).unwrap();
        assert!(f.z > 0.);
        assert_eq!(fsi.fluid().body_load(0), fsi.body_load(0));
        let acc = system.body(0).unwrap().accumulator(0).unwrap();
        assert_eq!(acc.force, f);
        fsi.step(&mut system, dt).unwrap();
        let v2 = system.body(0).unwrap().velocity;
        let expected = v.z + (f.z / MASS - 9.81) * dt;
        assert!((v2.z - expected).abs() < 1e-15, "{} {}", v2.z, expected);
        assert!((fsi.time() - 2. * dt).abs() < 1e-18);
        assert!((fsi.fluid().time() - 2. * dt).abs() < 1e-18);

        let (mut fsi, mut system) = setup();
        fsi.set_coupling_scheme(CouplingScheme::Sequential);
        fsi.step(&mut system, dt).unwrap();
        let (f, t) = fsi.body_load(0).unwrap();
        let v = system.body(0).unwrap().velocity;
        assert!((v.z - (f.z / MASS - 9.81) * dt).abs() < 1e-15);
        assert!(f.z > 0.);
        // The torque goes to the accumulator in body axes.
        let acc = system.body(0).unwrap().accumulator(0).unwrap();
        let back = system.body(0).unwrap().orientation.conjugate();
        assert!((acc.torque - back.rotate(t)).norm() < 1e-15);
    }

    /// The body states reach the markers: after a step the markers of the sphere sit at the
    /// pose of the multibody body, with the angular velocity turned into body axes.
    #[test]
    fn the_markers_follow_the_body_state() {
        let dt = 1e-4;
        let (mut fsi, mut system) = setup();
        let b = system.body_mut(0).unwrap();
        b.angular_velocity = Vec3::new(0., 0., 2.);
        b.velocity = Vec3::new(0.1, 0., 0.);
        fsi.set_coupling_scheme(CouplingScheme::Sequential);
        fsi.step(&mut system, dt).unwrap();
        // Sequential: the markers took the state of the step start, then the body moved.
        let start = fsi.fluid().num_fluid() + fsi.fluid().num_wall();
        let a = fsi.fluid().state();
        let w = Vec3::new(0., 0., 2.);
        for k in start..a.position.len() {
            let r = a.position[k] - Vec3::new(0., 0., 0.1);
            let v = Vec3::new(0.1, 0., 0.) + w.cross(r);
            assert!((a.velocity[k] - v).norm() < 1e-12, "{k}");
        }
        // Concurrent: the state of the step end goes to the markers at the exchange.
        fsi.set_coupling_scheme(CouplingScheme::Concurrent);
        fsi.step(&mut system, dt).unwrap();
        let b = system.body(0).unwrap();
        let a = fsi.fluid().state();
        for k in start..a.position.len() {
            let r = a.position[k] - b.position;
            let v = b.velocity + b.angular_velocity.cross(r);
            assert!((a.velocity[k] - v).norm() < 1e-12, "{k}");
        }
    }

    /// The fluid advances in steps of its own size inside a longer coupling step, the last cut
    /// at the end; the multibody system in steps of its own.
    #[test]
    fn substeps_end_at_the_coupling_step() {
        let (mut fsi, mut system) = setup();
        assert!(fsi.set_step_size_mbd(1e-4));
        fsi.step(&mut system, 2.5e-4).unwrap();
        assert!((fsi.fluid().time() - 2.5e-4).abs() < 1e-18);
        assert!((system.time() - 2.5e-4).abs() < 1e-18);
        assert_eq!(fsi.step_sizes(), (1e-4, 1e-4));
    }

    #[test]
    fn rejections_leave_both_systems_unchanged() {
        let (mut fsi, mut system) = setup();
        fsi.step(&mut system, 1e-4).unwrap();
        let (f0, s0) = (fsi.clone(), system.clone());
        assert_eq!(fsi.step(&mut system, 0.), Err(Error::InvalidInput));
        assert_eq!(fsi.step(&mut system, f64::NAN), Err(Error::InvalidInput));
        assert!(!fsi.set_step_size_mbd(-1.));
        assert_eq!(fsi, f0);
        // A coupling step of more than MAX_SUBSTEPS steps of either phase is refused: a step of
        // 1e13 s with a fluid step of 1e-4 s would never end (t + h rounds to t).
        assert_eq!(fsi.step(&mut system, 1e13), Err(Error::InvalidInput));
        let most = MAX_SUBSTEPS as f64 * 1e-4;
        assert_eq!(fsi.step(&mut system, most * 1.01), Err(Error::InvalidInput));
        assert!(fsi.set_step_size_mbd(1e-12));
        assert_eq!(fsi.step(&mut system, 1e-4), Err(Error::InvalidInput));
        assert!(fsi.set_step_size_mbd(1e-4));
        assert_eq!((fsi.fluid(), fsi.time()), (f0.fluid(), f0.time()));
        assert_eq!(system.time(), s0.time());
        // A multibody step that fails after the fluid step of the SEQUENTIAL scheme: both
        // systems and the reported load keep their state.
        system.joints.push(crate::joints::Joint::Guide {
            body: 42,
            origin: Vec3::ZERO,
            axis: Vec3::X,
        });
        for scheme in [CouplingScheme::Sequential, CouplingScheme::Concurrent] {
            fsi.set_coupling_scheme(scheme);
            assert_eq!(
                fsi.step(&mut system, 1e-4),
                Err(Error::Rigid(physics::Error::ConstraintFailure))
            );
            assert_eq!(fsi.fluid(), f0.fluid());
            assert_eq!(fsi.body_load(0), f0.body_load(0));
            assert_eq!(fsi.time(), f0.time());
            assert_eq!(system.time(), s0.time());
            assert_eq!(
                system.body(0).unwrap().velocity,
                s0.body(0).unwrap().velocity
            );
        }
        system.joints.clear();
        // Construction: wrong body count, unknown body, bad step; the system is unchanged.
        let fluid = f0.fluid().clone();
        let count = s0.body(0).unwrap().accumulator_count();
        let mut s = s0.clone();
        for (bodies, step) in [(&[][..], 1e-4), (&[7][..], 1e-4), (&[0][..], 0.)] {
            assert_eq!(
                FsiSystem::new(fluid.clone(), &mut s, bodies, step),
                Err(Error::InvalidInput)
            );
        }
        assert_eq!(s.body(0).unwrap().accumulator_count(), count);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{joints::Joint, physics::Body};

    fn setup() -> (Fluid, System, Coupling) {
        let mut f = Fluid::new(0.1, 1., 1000., 20., 0.001, Vec3::ZERO).unwrap();
        f.add_particle(Vec3::new(0.1, 0.2, 0.), Vec3::ZERO, 1001.)
            .unwrap();
        let mut s = System::default();
        s.add_body(Body::new(2., Vec3::ZERO).unwrap());
        let mut c = Coupling::default();
        c.attach(&s, 0, &[Vec3::Y * 0.2]).unwrap();
        (f, s, c)
    }

    #[test]
    fn all_bodies_share_one_marker_limit() {
        let (_, mut s, mut c) = setup();
        let wall = s.add_body(Body::new(1., Vec3::ZERO).unwrap());
        let points = vec![Vec3::X; MAX_MARKERS / 2];
        c.attach(&s, 0, &points).unwrap();
        // One marker of the first call leaves no room for a second half.
        assert_eq!(c.attach(&s, wall, &points), Err(Error::InvalidAttachment));
        assert!(c.load(wall).is_none());
        c.attach(&s, wall, &points[1..]).unwrap();
        assert_eq!(c.attach(&s, 0, &[Vec3::X]), Err(Error::InvalidAttachment));
    }

    #[test]
    fn action_reaction_and_moment_arm() {
        let (mut f, mut s, mut c) = setup();
        let dt = 1e-4;
        c.step(&mut f, &mut s, dt).unwrap();
        let load = c.load(0).unwrap();
        assert!(load.force.x < 0.);
        assert!((load.torque.z + 0.2 * load.force.x).abs() < 1e-12);
        assert!((s.body(0).unwrap().angular_velocity.z - load.torque.z * dt).abs() < 1e-12);
        for _ in 0..50 {
            c.step(&mut f, &mut s, dt).unwrap();
            let momentum = f.particle(0).unwrap().velocity + s.body(0).unwrap().velocity * 2.;
            assert!(momentum.norm() < 1e-10);
        }
        assert_eq!(f.time(), s.time());
    }

    #[test]
    fn failed_projection_restores_both_systems_and_loads() {
        let (mut f, mut s, mut c) = setup();
        let initial = *f.particle(0).unwrap();
        s.body_mut(0).unwrap().apply_force(Vec3::Z * 2.);
        s.joints.push(Joint::Guide {
            body: 42,
            origin: Vec3::ZERO,
            axis: Vec3::X,
        });
        assert_eq!(
            c.step(&mut f, &mut s, 1e-4),
            Err(Error::Rigid(physics::Error::ConstraintFailure))
        );
        assert_eq!(f.particle(0), Some(&initial));
        assert_eq!(f.time(), 0.);
        assert_eq!(s.time(), 0.);
        assert_eq!(c.load(0).unwrap().force, Vec3::ZERO);
        s.joints.clear();
        c.step(&mut f, &mut s, 1e-4).unwrap();
        assert_eq!(s.body(0).unwrap().velocity.z, 1e-4);
        s.step(1e-4).unwrap();
        assert_eq!(c.step(&mut f, &mut s, 1e-4), Err(Error::ClockMismatch));
    }
}
