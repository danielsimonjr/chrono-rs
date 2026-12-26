//! ChPreciceAdapterMbs: a rigid multibody [System] as the participant of a
//! preCICE coupling.
//!
//! Coupling bodies (`ChBodyAuxRef`) exchange data at their reference frame
//! origins (`RIGID_BODY_REFS`) or at points fixed in their reference frames
//! (`RIGID_BODY_POINTS`). Forces in world axes are applied at the reference
//! origin or at the points and torques in world axes are applied to the body,
//! both through one force accumulator per body that is emptied before every
//! read. Positions, rotation vectors, displacements from the initial pose,
//! velocities and accelerations are written in world axes. A checkpoint holds
//! the positions and velocities of the system (`StateGather`).
//!
//! Units: m, s, kg, N, N m, rad.
//!
//! A coupling with added-mass meshes puts the infinite-frequency added mass
//! of `ChLoadHydrodynamics` on the coupling bodies ([Mbs::set_added_mass_blocks]),
//! plus the increments that other participants send. It is solved with the
//! step of the system (module `hydro_load`), which must have no contacts.
//!
//! [Mbs::from_yaml] is the constructor from a YAML model. The output frames
//! of the adapter hold the coupling bodies.
//!
//! ANCF cables ([Mbs::set_cables]) exchange the states of their nodes and
//! take nodal forces (`FEA_MESH_NODES`). They move with the bodies of their own
//! model ([Motion]), beside the rigid system, and cannot be rolled back: an
//! implicit window is refused. `FEA_MESH_POINTS` is not implemented in the
//! C++ either.
use super::fea::{FeaPart, SystemMesh};
use super::{
    hydro_load, mbs_yaml, Adapter, Block, DataType, Error, MeshType, OutputDb, Participant, Solver,
};
use crate::chrono_io::output::{BodyState, Components, FrameState};
use crate::chrono_io::utils_hdf5::{read_double, read_matrix, Quirks};
use crate::math::{Frame, Quat, Vec3};
use crate::mbs_yaml::cable::Motion;
use crate::physics::{Body, System};
use crate::tdpf::added_mass::{
    shift_self_block, shift_transformation, AddedMass, AddedMassFrame, Matrix6,
    MAX_BODIES as MAX_HYDRO_BODIES,
};
use crate::timer::Timer;

/// Most coupling bodies, and most points on one body.
pub const MAX_BODIES: usize = 4096;
pub const MAX_POINTS: usize = 1 << 20;

/// `BeforeStepDynamicsCallback` and `AfterStepDynamicsCallback`: called with
/// the system, the step start time and the step size, in seconds.
pub type StepCallback = Box<dyn FnMut(&mut System, f64, f64)>;

/// A monotonic clock in nanoseconds that advances on its own.
pub type Clock = Box<dyn FnMut() -> u64>;

/// `m_enforce_realtime` and `m_rt_timer`.
struct Realtime {
    on: bool,
    clock: Option<Clock>,
    timer: Timer,
}

impl Realtime {
    /// The timer starts with the participant, as ChRealtimeStepTimer does.
    fn new(clock: Option<Clock>) -> Self {
        let mut timer = Timer::default();
        let mut clock = clock;
        if let Some(clock) = &mut clock {
            timer.start_at(clock(), true);
        }
        Self {
            on: false,
            clock,
            timer,
        }
    }

    fn platform() -> Option<Clock> {
        #[cfg(not(target_arch = "wasm32"))]
        {
            let origin = std::time::Instant::now();
            Some(Box::new(move || origin.elapsed().as_nanos() as u64))
        }
        #[cfg(target_arch = "wasm32")]
        None
    }

    /// `Spin(step)`, if real time is enforced and there is a clock.
    fn spin(&mut self, step: f64) -> Result<(), Error> {
        match &mut self.clock {
            Some(clock) if self.on => self
                .timer
                .spin_with(step, clock, |_| std::hint::spin_loop())
                .ok_or(Error::Solver),
            _ => Ok(()),
        }
    }
}

/// CouplingBody.
#[derive(Debug, Clone, PartialEq)]
struct CouplingBody {
    body: usize,
    /// Points in the body reference frame, in m.
    points: Vec<Vec3>,
    /// Reference frame in world coordinates when the body was added.
    initial: Frame,
    accumulator: usize,
}

/// Positions and velocities of a mesh.
type MeshState = (Vec<f64>, Vec<f64>);

/// Checkpoint of `ChPreciceAdapterMbs`.
#[derive(Debug, Clone, PartialEq)]
struct Checkpoint {
    time: f64,
    x: Vec<f64>,
    v: Vec<f64>,
    /// Index and state (`Mesh::state`) of each mesh of the system.
    meshes: Vec<(usize, MeshState)>,
}

/// The added mass of the coupling bodies.
#[derive(Debug, Clone, Default)]
struct Hydro {
    /// `m_added_mass_blocks`: baseline blocks, 6 × 6n row-major per body.
    blocks: Option<Vec<Vec<f64>>>,
    /// `m_added_mass_from_file`.
    from_file: bool,
    frame: AddedMassFrame,
    /// `m_added_mass_ref_points`, in the body reference frames (m).
    points: Vec<Vec3>,
    /// `m_added_mass_shifts`, set at initialization.
    shifts: Vec<Matrix6>,
    /// `m_hydro_load`, created at initialization.
    load: Option<AddedMass>,
}

/// ChPreciceAdapterMbs over a rigid [System]. Use it as the [Solver] of an
/// [Adapter] that holds the coupling meshes.
pub struct Mbs {
    system: System,
    time_step: f64,
    bodies: Vec<CouplingBody>,
    checkpoint: Option<Checkpoint>,
    before: Option<StepCallback>,
    after: Option<StepCallback>,
    compiled_quirks: bool,
    /// Gravity of the last `ChSystem::Update` (m/s²), None before the first step.
    updated_gravity: Option<Vec3>,
    hydro: Hydro,
    /// Received added-mass increments were rejected; the next step fails.
    rejected_increments: bool,
    /// Set by node forces that are not finite or whose mesh is gone.
    rejected_forces: bool,
    realtime: Realtime,
    /// COM accelerations at the last ChSystem::Update, per coupling body, for
    /// the compiled output.
    stale: Vec<Accelerations>,
    /// The solver settings and motors of a YAML model.
    pub(super) model: Option<mbs_yaml::ModelStep>,
    pub(super) fea: Option<FeaPart>,
    /// The coupled meshes of the system.
    system_meshes: Vec<SystemMesh>,
}

/// `ChFrameMoving` accelerations of the COM frame of a body: of the position
/// (m/s²) and the second derivative of the quaternion (1/s²).
type Accelerations = (Vec3, Quat);

fn add(a: Quat, b: Quat) -> Quat {
    Quat::new(a.w + b.w, a.x + b.x, a.y + b.y, a.z + b.z)
}

fn pure(v: Vec3) -> Quat {
    Quat::new(0., v.x, v.y, v.z)
}

fn accelerations(b: &Body) -> Accelerations {
    let q = b.orientation;
    let rate = pure(b.angular_velocity * 0.5) * q;
    let second = add(
        pure(b.angular_acceleration * 0.5) * q,
        pure(b.angular_velocity * 0.5) * rate,
    );
    (b.acceleration, second)
}

/// The reference frame accelerations that ChBodyAuxRef::Update computes at
/// the current pose and velocity of `b` from the stored COM accelerations.
fn reference_accelerations(b: &Body, (linear, second): Accelerations) -> (Vec3, Vec3) {
    let q = b.orientation;
    let rate = pure(b.angular_velocity * 0.5) * q;
    // The reference origin in the COM frame.
    let p = q
        .conjugate()
        .rotate(b.reference_moving_frame().frame.position - b.position);
    let bent = (second * pure(p) * q.conjugate()).vector() * 2.;
    let turned = (rate * pure(p) * rate.conjugate()).vector() * 2.;
    (
        linear + bent + turned,
        (second * q.conjugate()).vector() * 2.,
    )
}

/// What ChOutput::WriteBodies takes from a body; `stale` holds the COM
/// accelerations of its last ChBodyAuxRef::Update when compiled.
fn body_state(b: &Body, stale: Option<Accelerations>) -> BodyState {
    let moving = b.reference_moving_frame();
    let (ref_acc, ref_ang_acc) = match stale {
        Some(stale) => reference_accelerations(b, stale),
        None => (moving.acceleration, b.angular_acceleration),
    };
    let turning = |lin_vel, lin_acc, ang_acc, frame: Frame| FrameState {
        pos: frame.position,
        rot: frame.rotation,
        lin_vel,
        ang_vel: b.angular_velocity,
        lin_acc,
        ang_acc,
    };
    BodyState {
        id: b.identifier() as i32,
        name: b.name().into_owned(),
        com: turning(
            b.velocity,
            b.acceleration,
            b.angular_acceleration,
            Frame::new(b.position, b.orientation),
        ),
        reference: turning(moving.velocity, ref_acc, ref_ang_acc, moving.frame),
    }
}

fn vector(dim: usize, v: Vec3) -> [f64; 3] {
    match dim {
        2 => [v.x, v.y, 0.],
        _ => [v.x, v.y, v.z],
    }
}

fn read_vector(dim: usize, values: &[f64]) -> Vec3 {
    match dim {
        2 => Vec3::new(values[0], values[1], 0.),
        _ => Vec3::new(values[0], values[1], values[2]),
    }
}

/// An angular quantity: three components, or the z component for one.
fn angular(dim: usize, v: Vec3) -> [f64; 3] {
    match dim {
        1 => [v.z, 0., 0.],
        _ => [v.x, v.y, v.z],
    }
}

fn read_angular(dim: usize, values: &[f64]) -> Vec3 {
    match dim {
        1 => Vec3::new(0., 0., values[0]),
        _ => Vec3::new(values[0], values[1], values[2]),
    }
}

impl Mbs {
    /// `ChPreciceAdapterMbs(config, sys, time_step)`: the solver takes steps
    /// of at most `time_step` seconds, a finite positive number.
    pub fn new(system: System, time_step: f64) -> Result<Self, Error> {
        if !(time_step > 0. && time_step.is_finite()) {
            return Err(Error::InvalidInput);
        }
        Ok(Self {
            system,
            time_step,
            bodies: Vec::new(),
            checkpoint: None,
            before: None,
            after: None,
            compiled_quirks: false,
            updated_gravity: None,
            hydro: Hydro::default(),
            rejected_increments: false,
            rejected_forces: false,
            realtime: Realtime::new(Realtime::platform()),
            stale: Vec::new(),
            model: None,
            fea: None,
            system_meshes: Vec::new(),
        })
    }

    /// GetSystem.
    pub fn system(&self) -> &System {
        &self.system
    }
    pub fn system_mut(&mut self) -> &mut System {
        &mut self.system
    }
    pub fn time_step(&self) -> f64 {
        self.time_step
    }
    /// GetNumFsiBodies.
    pub fn num_bodies(&self) -> usize {
        self.bodies.len()
    }

    /// AddCouplingBody: body `body` of the system with `points` in its
    /// reference frame (m), before initialization. Records the reference
    /// frame as the initial pose and allocates a force accumulator. A body
    /// that is not in the system, a non-finite point or too many entries are
    /// rejected with the state unchanged.
    pub fn add_coupling_body(&mut self, body: usize, points: &[Vec3]) -> Result<(), Error> {
        if self.checkpoint.is_some()
            || self.bodies.len() >= MAX_BODIES
            || points.len() > MAX_POINTS
            || !points.iter().all(|p| p.is_finite())
        {
            return Err(Error::InvalidInput);
        }
        let b = self.system.body_mut(body).ok_or(Error::InvalidInput)?;
        let initial = b.reference_moving_frame().frame;
        if !initial.position.is_finite() || !initial.rotation.is_finite() {
            return Err(Error::InvalidInput);
        }
        let accumulator = b.add_accumulator().ok_or(Error::InvalidInput)?;
        self.bodies.push(CouplingBody {
            body,
            points: points.to_vec(),
            initial,
            accumulator,
        });
        Ok(())
    }

    /// `EnforceRealtime`: wait after each step until the step size has
    /// passed since the last wait, or since the participant was created
    /// (false by default). The wait is a busy wait on the platform clock. In
    /// Wasm there is no clock: the steps run on without a wait, unless
    /// [Mbs::set_clock] gives one.
    pub fn enforce_realtime(&mut self, realtime: bool) {
        self.realtime.on = realtime;
    }
    pub fn realtime(&self) -> bool {
        self.realtime.on
    }
    /// Replaces the clock of the soft real time and restarts its interval.
    /// The clock must advance between calls, else a wait never ends.
    pub fn set_clock(&mut self, clock: Clock) {
        let on = self.realtime.on;
        self.realtime = Realtime::new(Some(clock));
        self.realtime.on = on;
    }

    /// Indexes in the system of the coupling bodies, in the order they were
    /// added.
    pub fn coupling_bodies(&self) -> Vec<usize> {
        self.bodies.iter().map(|c| c.body).collect()
    }

    /// Points of all coupling bodies and nodes of all coupled cables and
    /// meshes together.
    pub fn num_points(&self) -> usize {
        let nodes = self.node_vertices().len();
        nodes + self.bodies.iter().map(|c| c.points.len()).sum::<usize>()
    }

    /// The accelerations that the next ChSystem::Update finds, for the
    /// compiled output.
    fn stored_accelerations(&self) -> Vec<Accelerations> {
        if !self.compiled_quirks {
            return Vec::new();
        }
        let bodies = self.bodies.iter().filter_map(|c| self.system.body(c.body));
        bodies.map(accelerations).collect()
    }

    /// `m_output_data`: the output state of the coupling bodies, in the
    /// order they were added. With compiled quirks the accelerations of the
    /// reference frames lag: the implicit Euler step updates a ChBodyAuxRef
    /// before it stores the new COM accelerations
    /// (ChTimestepperImplicit.cpp:678), so ChOutput writes those that follow
    /// from the previous step.
    pub fn output_components(&self) -> Components {
        Components {
            bodies: self
                .bodies
                .iter()
                .enumerate()
                .filter_map(|(i, c)| {
                    let stale = self.stale.get(i).copied();
                    self.system.body(c.body).map(|b| body_state(b, stale))
                })
                .collect(),
            mesh_nodes: self
                .fea
                .as_ref()
                .map(FeaPart::output_nodes)
                .unwrap_or_default(),
            ..Components::default()
        }
    }

    /// `SetAddedMassBlocks(blocks)`: one baseline block of 6 × 6n
    /// coefficients (row-major; kg, kg·m, kg·m²) per coupling body, before
    /// initialization. A coupling without added-mass meshes ignores them.
    /// The number of blocks and their sizes are checked at initialization. A
    /// nonfinite value or more than [MAX_HYDRO_BODIES] blocks are rejected
    /// with the state unchanged.
    pub fn set_added_mass_blocks(&mut self, blocks: &[Vec<f64>]) -> Result<(), Error> {
        self.store_blocks(blocks.to_vec(), false)
    }

    fn store_blocks(&mut self, blocks: Vec<Vec<f64>>, from_file: bool) -> Result<(), Error> {
        if self.checkpoint.is_some()
            || blocks.len() > MAX_HYDRO_BODIES
            || !blocks.iter().flatten().all(|v| v.is_finite())
        {
            return Err(Error::InvalidInput);
        }
        self.hydro.blocks = Some(blocks);
        self.hydro.from_file = from_file;
        Ok(())
    }

    /// `SetAddedMassBlocks(h5_filename)`: the infinite-frequency added mass
    /// of a BEMIO file (its bytes), times the density of the file, for the
    /// coupling bodies added so far. A file without these datasets is
    /// rejected with the state unchanged.
    pub fn set_added_mass_file(&mut self, bytes: &[u8]) -> Result<(), Error> {
        if self.bodies.len() > MAX_HYDRO_BODIES {
            return Err(Error::InvalidInput);
        }
        let quirks = Quirks::default();
        let file = crate::hdf5::File::parse(bytes).map_err(|_| Error::InvalidInput)?;
        let rho = read_double(&file, "simulation_parameters/rho", quirks)
            .map_err(|_| Error::InvalidInput)?;
        let mut blocks = Vec::new();
        for i in 1..=self.bodies.len() {
            let name = format!("body{i}/hydro_coeffs/added_mass/inf_freq");
            let m = read_matrix(&file, &name, quirks).map_err(|_| Error::InvalidInput)?;
            blocks.push(m.values.iter().map(|v| v * rho).collect());
        }
        self.store_blocks(blocks, true)
    }

    /// `SetAddedMassFrame`: the axes of the coefficients, before
    /// initialization. Those of a file are always in inertial axes.
    pub fn set_added_mass_frame(&mut self, frame: AddedMassFrame) -> Result<(), Error> {
        if self.checkpoint.is_some() {
            return Err(Error::InvalidInput);
        }
        self.hydro.frame = frame;
        Ok(())
    }

    /// `SetAddedMassReferencePoints`: the points about which the
    /// coefficients are given, one per coupling body in its reference frame
    /// (m), before initialization; none for the reference origins. The
    /// number is checked at initialization.
    pub fn set_added_mass_reference_points(&mut self, points: &[Vec3]) -> Result<(), Error> {
        if self.checkpoint.is_some()
            || points.len() > MAX_HYDRO_BODIES
            || !points.iter().all(|p| p.is_finite())
        {
            return Err(Error::InvalidInput);
        }
        self.hydro.points = points.to_vec();
        Ok(())
    }

    /// The added mass applied to the coupling bodies, after initialization
    /// and with the last received increments; `None` without added mass.
    pub fn added_mass(&self) -> Option<&AddedMass> {
        self.hydro.load.as_ref()
    }

    /// The added-mass part of InitializeParticipant.
    fn create_load(&self, dynamic: bool) -> Result<Option<(Vec<Matrix6>, AddedMass)>, Error> {
        let n = self.bodies.len();
        let zero;
        let blocks = match (&self.hydro.blocks, dynamic) {
            (Some(blocks), _) => blocks,
            (None, true) if n <= MAX_HYDRO_BODIES => {
                zero = vec![vec![0.; 36 * n]; n];
                &zero
            }
            (None, true) => return Err(Error::AddedMass),
            (None, false) => return Ok(None),
        };
        let (frame, points) = (self.hydro.frame, &self.hydro.points);
        if blocks.len() != n
            || !(points.is_empty() || points.len() == n)
            || (self.hydro.from_file && frame != AddedMassFrame::Inertial)
        {
            return Err(Error::AddedMass);
        }
        let mut load = AddedMass::new(blocks, frame).map_err(|_| Error::AddedMass)?;
        let mut shifts = Vec::with_capacity(n);
        for (i, c) in self.bodies.iter().enumerate() {
            let point = points.get(i).copied().unwrap_or(Vec3::ZERO);
            shifts.push(shift_transformation(
                self.reference(c)?.rotation,
                point,
                frame,
            ));
        }
        load.shift(&shifts).map_err(|_| Error::AddedMass)?;
        Ok(Some((shifts, load)))
    }

    /// The FEA model of the participant: cables with the bodies that carry
    /// them, before initialization. Its step size must be that of the
    /// participant, whose rigid system is stepped beside it. Rejected with
    /// the state unchanged: another step size, a model that has run or a
    /// second model.
    pub fn set_cables(&mut self, motion: Motion) -> Result<(), Error> {
        if self.checkpoint.is_some()
            || self.fea.is_some()
            || motion.time() != 0.
            || motion.model().timestep != self.time_step
        {
            return Err(Error::InvalidInput);
        }
        self.fea = Some(FeaPart::new(motion));
        Ok(())
    }

    /// The cables of [Mbs::set_cables].
    pub fn cables(&self) -> Option<&Motion> {
        self.fea.as_ref().map(FeaPart::motion)
    }

    /// AddCouplingFEAMesh: the cable `name` of [Mbs::set_cables], all of
    /// whose nodes are exchanged, before initialization. An unknown name is
    /// rejected.
    pub fn add_coupling_mesh(&mut self, name: &str) -> Result<(), Error> {
        if self.checkpoint.is_some() {
            return Err(Error::InvalidInput);
        }
        self.fea.as_mut().ok_or(Error::InvalidInput)?.couple(name)
    }

    /// `AddCouplingFEAMesh` for mesh `mesh` of the system
    /// ([System::add_mesh]), before initialization: every node with a
    /// position is exchanged through the coupling meshes of type
    /// `FEA_MESH_NODES`, in the order of the calls after the cables of
    /// [Mbs::add_coupling_mesh]. The forces go to an accumulator of their own
    /// on each node, and elements on two nodes are the edges. Rejected with
    /// the state unchanged: an unknown mesh, one without such a node, and
    /// more than 4096 meshes or 2^20 nodes. The mesh must
    /// keep its nodes; a step fails without them.
    pub fn add_coupling_system_mesh(&mut self, mesh: usize) -> Result<(), Error> {
        let nodes = self.system.mesh(mesh).ok_or(Error::InvalidInput)?;
        if self.checkpoint.is_some()
            || self.system_meshes.len() >= MAX_BODIES
            || self.node_vertices().len() + nodes.node_count() > MAX_POINTS
        {
            return Err(Error::InvalidInput);
        }
        let coupled = SystemMesh::new(&mut self.system, mesh)?;
        self.system_meshes.push(coupled);
        Ok(())
    }

    /// The initial positions of all exchanged nodes.
    fn node_vertices(&self) -> Vec<Vec3> {
        let mut out = self.fea.as_ref().map_or(Vec::new(), FeaPart::vertices);
        out.extend(self.system_meshes.iter().flat_map(SystemMesh::vertices));
        out
    }

    /// `RegisterFeaMeshEdges`.
    fn node_edges(&self) -> Vec<[usize; 2]> {
        let mut out = self.fea.as_ref().map_or(Vec::new(), FeaPart::edges);
        let mut first = self.fea.as_ref().map_or(0, |f| f.vertices().len());
        for m in &self.system_meshes {
            out.extend(m.edges(&self.system, first));
            first += m.vertices().count();
        }
        out
    }

    /// Reproduce the compiled gravity timing: `ChBody` caches its weight at
    /// `ChSystem::Update`, which runs at the end of a step, at the first step
    /// and after a checkpoint is read, so a gravity set by a frame
    /// acceleration (SetSolverGravity) acts one step late. By default it
    /// acts in the step it is set for, as ApplyFrameAcceleration documents.
    /// The compiled timing is reproduced for a system without NSC contacts
    /// only: a ChSystemNSC with contacts in the previous or the current step
    /// updates before the step (ChSystem.cpp:1662) and uses the new gravity.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// RegisterBeforeStepDynamicsCallback.
    pub fn set_before_step(&mut self, callback: Option<StepCallback>) {
        self.before = callback;
    }
    /// RegisterAfterStepDynamicsCallback.
    pub fn set_after_step(&mut self, callback: Option<StepCallback>) {
        self.after = callback;
    }

    /// The checks of InitializeParticipant on one data block.
    fn check_data(kind: MeshType, mesh_dim: usize, read: bool, data: DataType, dim: usize) -> bool {
        use DataType as D;
        let angular = (mesh_dim == 3 && dim == 3) || (mesh_dim == 2 && dim == 1);
        let fea = matches!(kind, MeshType::FeaMeshNodes | MeshType::FeaMeshPoints);
        let body = matches!(kind, MeshType::RigidBodyRefs | MeshType::RigidBodyPoints);
        match (read, data) {
            (true, D::Forces) => dim == mesh_dim,
            (true, D::Torques) => !fea && angular,
            (
                false,
                D::Positions | D::Displacements | D::LinearVelocities | D::LinearAccelerations,
            ) => dim == mesh_dim,
            (false, D::Rotations | D::AngularVelocities | D::AngularAccelerations) => {
                kind == MeshType::RigidBodyRefs && angular
            }
            // GENERIC passes the C++ checks; a body mesh then throws at the
            // first exchange (ReadBodyRefData, WriteBodyRefData, ...).
            (_, D::Generic) => !body,
            _ => false,
        }
    }

    fn validate<P: Participant>(
        &self,
        adapter: &Adapter<P>,
    ) -> Result<Vec<(String, Vec<Vec3>)>, Error> {
        let mut meshes = Vec::new();
        for mesh in adapter.mesh_names() {
            let dim = adapter.mesh_dimensions(mesh).ok_or(Error::State)?;
            if !(2..=3).contains(&dim) {
                return Err(Error::Interface);
            }
            let kind = adapter.mesh_type(mesh).ok_or(Error::State)?;
            for (read, names) in [
                (true, adapter.read_names(mesh)),
                (false, adapter.write_names(mesh)),
            ] {
                for data in names {
                    if adapter.data_used(mesh, data) != Some(true) {
                        continue;
                    }
                    let t = adapter.data_type(mesh, data).ok_or(Error::State)?;
                    let d = adapter.data_dimensions(mesh, data).ok_or(Error::State)?;
                    if !Self::check_data(kind, dim, read, t, d) {
                        return Err(Error::Interface);
                    }
                }
            }
            let mut vertices = Vec::new();
            match kind {
                MeshType::Generic => {}
                MeshType::RigidBodyRefs => {
                    for c in &self.bodies {
                        vertices.push(self.reference(c)?.position);
                    }
                }
                MeshType::RigidBodyPoints => {
                    for c in &self.bodies {
                        if c.points.is_empty() {
                            return Err(Error::Interface);
                        }
                        vertices.extend(c.points.iter().map(|p| c.initial.transform_point(*p)));
                    }
                }
                // The C++ asserts a coupled FEA mesh here.
                MeshType::FeaMeshNodes => {
                    vertices = self.node_vertices();
                    if vertices.is_empty() {
                        return Err(Error::Interface);
                    }
                }
                // Not implemented in the C++ either.
                MeshType::FeaMeshPoints => return Err(Error::Interface),
            }
            meshes.push((mesh.to_owned(), vertices));
        }
        Ok(meshes)
    }

    fn reference(&self, c: &CouplingBody) -> Result<Frame, Error> {
        let b = self.system.body(c.body).ok_or(Error::State)?;
        Ok(b.reference_moving_frame().frame)
    }

    /// The blocks of ReadBodyRefData and ReadBodyMeshData on the accumulators.
    fn apply<P: Participant>(&mut self, adapter: &Adapter<P>) {
        for c in &self.bodies {
            if let Some(b) = self.system.body_mut(c.body) {
                b.empty_accumulator(c.accumulator);
            }
        }
        if let Some(fea) = &mut self.fea {
            fea.clear_forces();
        }
        let mut valid = true;
        for m in &self.system_meshes {
            valid &= m.clear_forces(&mut self.system).is_ok();
        }
        self.rejected_forces = !valid;
        for mesh in adapter.mesh_names() {
            let kind = adapter.mesh_type(mesh);
            if kind == Some(MeshType::FeaMeshNodes) {
                self.apply_node_forces(adapter, mesh);
                continue;
            }
            if !matches!(
                kind,
                Some(MeshType::RigidBodyRefs | MeshType::RigidBodyPoints)
            ) {
                continue;
            }
            let points = kind == Some(MeshType::RigidBodyPoints);
            for data in adapter.read_names(mesh) {
                if adapter.data_used(mesh, data) != Some(true) {
                    continue;
                }
                let (Some(t), Some(dim), Some(values)) = (
                    adapter.data_type(mesh, data),
                    adapter.data_dimensions(mesh, data),
                    adapter.data_block(mesh, data),
                ) else {
                    continue;
                };
                let mut chunks = values.chunks_exact(dim.max(1));
                for c in &self.bodies {
                    let Some(b) = self.system.body_mut(c.body) else {
                        continue;
                    };
                    let reference = b.reference_moving_frame().frame;
                    let count = if points { c.points.len() } else { 1 };
                    for k in 0..count {
                        let Some(v) = chunks.next() else { break };
                        match t {
                            DataType::Forces => {
                                let at = if points {
                                    reference.transform_point(c.points[k])
                                } else {
                                    reference.position
                                };
                                b.accumulate_force(c.accumulator, read_vector(dim, v), at, false);
                            }
                            DataType::Torques => {
                                b.accumulate_torque(c.accumulator, read_angular(dim, v), false);
                            }
                            _ => {}
                        }
                    }
                }
            }
        }
    }

    /// ReadFeaNodeData.
    fn apply_node_forces<P: Participant>(&mut self, adapter: &Adapter<P>, mesh: &str) {
        for data in adapter.read_names(mesh) {
            if adapter.data_used(mesh, data) != Some(true)
                || adapter.data_type(mesh, data) != Some(DataType::Forces)
            {
                continue;
            }
            if let (Some(dim), Some(values)) = (
                adapter.data_dimensions(mesh, data),
                adapter.data_block(mesh, data),
            ) {
                let mut forces = values.chunks_exact(dim.max(1)).map(|v| read_vector(dim, v));
                if let Some(fea) = &mut self.fea {
                    fea.add_forces(&mut forces);
                }
                for m in &self.system_meshes {
                    let own = forces.by_ref().take(m.vertices().count());
                    self.rejected_forces |= m.add_forces(&mut self.system, own).is_err();
                }
            }
        }
    }

    /// The values of one write block of WriteBodyRefData, WriteBodyMeshData or
    /// WriteFeaNodeData.
    fn values(&self, kind: MeshType, data: DataType, dim: usize) -> Vec<f64> {
        let mut out = Vec::new();
        if kind == MeshType::FeaMeshNodes {
            let own = |m: &SystemMesh| m.values(&self.system, data).unwrap_or_default();
            let cables = self.fea.iter().flat_map(|f| f.values(data));
            for v in cables.chain(self.system_meshes.iter().flat_map(own)) {
                out.extend_from_slice(&vector(dim, v)[..dim]);
            }
            return out;
        }
        for c in &self.bodies {
            let Some(b) = self.system.body(c.body) else {
                continue;
            };
            let moving = b.reference_moving_frame();
            let reference = moving.frame;
            let mut push = |v: [f64; 3], n: usize| out.extend_from_slice(&v[..n]);
            if kind == MeshType::RigidBodyRefs {
                let v = match data {
                    DataType::Positions => vector(dim, reference.position),
                    DataType::Rotations => angular(
                        dim,
                        reference.rotation.rotation_vector().unwrap_or(Vec3::ZERO),
                    ),
                    DataType::Displacements => vector(dim, reference.position - c.initial.position),
                    DataType::LinearVelocities => vector(dim, moving.velocity),
                    DataType::AngularVelocities => angular(dim, b.angular_velocity),
                    DataType::LinearAccelerations => vector(dim, moving.acceleration),
                    DataType::AngularAccelerations => angular(dim, b.angular_acceleration),
                    _ => [0.; 3],
                };
                push(v, dim);
                continue;
            }
            for p in &c.points {
                let com = b.reference_to_com.transform_point(*p);
                let v = match data {
                    DataType::Positions => reference.transform_point(*p),
                    DataType::Displacements => {
                        reference.transform_point(*p) - c.initial.transform_point(*p)
                    }
                    DataType::LinearVelocities => b.point_velocity(com),
                    DataType::LinearAccelerations => b.point_acceleration(com),
                    _ => Vec3::ZERO,
                };
                push(vector(dim, v), dim);
            }
        }
        out
    }

    fn gather(&self) -> Result<Checkpoint, Error> {
        let s = self.system.state_gather().map_err(|_| Error::Solver)?;
        Ok(Checkpoint {
            time: s.time,
            x: s.x,
            v: s.v,
            meshes: self
                .system
                .mesh_ids()
                .into_iter()
                .filter_map(|i| Some((i, self.system.mesh(i)?.state())))
                .collect(),
        })
    }
}

impl<P: Participant> Solver<P> for Mbs {
    /// InitializeParticipant: check every used data block against its mesh,
    /// register the vertices and allocate the checkpoint.
    fn initialize(&mut self, adapter: &mut Adapter<P>) -> Result<(), Error> {
        if self.checkpoint.is_some() {
            return Err(Error::State);
        }
        let meshes = self.validate(adapter)?;
        let config = adapter.configuration();
        let load = if config.added_mass {
            self.create_load(config.dynamic_added_mass)?
        } else {
            None
        };
        let checkpoint = self.gather()?;
        for (mesh, vertices) in &meshes {
            adapter.register_mesh(mesh, vertices)?;
            if adapter.mesh_type(mesh) == Some(MeshType::FeaMeshNodes) {
                adapter.register_edges(mesh, &self.node_edges())?;
            }
        }
        self.checkpoint = Some(checkpoint);
        if let Some((shifts, load)) = load {
            self.hydro.shifts = shifts;
            self.hydro.load = Some(load);
        }
        Ok(())
    }

    fn on_read_data(&mut self, adapter: &Adapter<P>) {
        self.apply(adapter);
    }

    fn on_write_data(&mut self, adapter: &mut Adapter<P>) -> Result<(), Error> {
        let mut blocks = Vec::new();
        for mesh in adapter.mesh_names() {
            let Some(kind) = adapter.mesh_type(mesh) else {
                continue;
            };
            if !matches!(
                kind,
                MeshType::RigidBodyRefs | MeshType::RigidBodyPoints | MeshType::FeaMeshNodes
            ) {
                continue;
            }
            for data in adapter.write_names(mesh) {
                if adapter.data_used(mesh, data) != Some(true) {
                    continue;
                }
                let t = adapter.data_type(mesh, data).ok_or(Error::State)?;
                let dim = adapter.data_dimensions(mesh, data).ok_or(Error::State)?;
                blocks.push((mesh.to_owned(), data.clone(), self.values(kind, t, dim)));
            }
        }
        for (mesh, data, values) in blocks {
            adapter.set_data_block(&mesh, &data, &values)?;
        }
        Ok(())
    }

    /// OnReadCheckpoint: scatter the saved state. A time other than the
    /// checkpoint time is rejected, as the C++ assertion does.
    fn on_read_checkpoint(&mut self, time: f64) -> Result<(), Error> {
        if self.checkpoint.as_ref().ok_or(Error::State)?.time != time {
            return Err(Error::Solver);
        }
        let stored = self.stored_accelerations();
        let c = self.checkpoint.as_ref().ok_or(Error::State)?;
        self.system
            .state_scatter(&c.x, &c.v, c.time)
            .map_err(|_| Error::Solver)?;
        for (i, (x, v)) in &c.meshes {
            let mesh = self.system.mesh_mut(*i).ok_or(Error::Solver)?;
            mesh.set_state(x, v).map_err(|_| Error::Solver)?;
        }
        self.updated_gravity = Some(self.system.gravity);
        self.stale = stored;
        Ok(())
    }

    /// OnWriteCheckpoint: gather the state at `time`. Refused with cables,
    /// whose state cannot be restored.
    fn on_write_checkpoint(&mut self, time: f64) -> Result<(), Error> {
        if self.fea.is_some() {
            return Err(Error::Solver);
        }
        let mut c = self.gather()?;
        c.time = time;
        self.checkpoint = Some(c);
        Ok(())
    }

    /// GetSolverTimeStep.
    fn time_step(&self, max: f64) -> f64 {
        self.time_step.min(max)
    }

    /// AdvanceParticipant: the callbacks around one system step. A start
    /// time other than the system time is rejected, as in C++.
    fn advance(&mut self, time: f64, dt: f64) -> Result<(), Error> {
        if time != self.system.time() || self.rejected_increments || self.rejected_forces {
            return Err(Error::Solver);
        }
        if let Some(f) = self.before.as_mut() {
            f(&mut self.system, time, dt);
        }
        let stored = self.stored_accelerations();
        let requested = self.system.gravity;
        if let (true, Some(late)) = (self.compiled_quirks, self.updated_gravity) {
            if self.system.mesh_ids().is_empty() {
                self.system.gravity = late;
            } else {
                // The meshes read the gravity in the step, only the weights
                // of the bodies are late.
                for i in 0..self.system.bodies().len() {
                    if let Some(body) = self.system.body_mut(i) {
                        body.apply_force((late - requested) * body.mass());
                    }
                }
            }
        }
        let model = self.model.as_ref();
        let advance = |s: &mut System, dt: f64| match model {
            Some(model) => model.advance(s, dt),
            None => s.step(dt).map_err(|_| Error::Solver),
        };
        let before = self.fea.is_some().then(|| self.system.clone());
        let mut result = match &self.hydro.load {
            Some(load) => {
                let ids: Vec<usize> = self.bodies.iter().map(|c| c.body).collect();
                hydro_load::step(&mut self.system, load, &ids, dt, &advance)
            }
            None => advance(&mut self.system, dt),
        };
        self.system.gravity = requested;
        if let (Ok(()), Some(fea), Some(before)) = (result, &mut self.fea, before) {
            result = fea.step(dt);
            if result.is_err() {
                self.system = before;
                self.system.gravity = requested;
            }
        }
        result?;
        self.updated_gravity = Some(requested);
        self.stale = stored;
        if let Some(f) = self.after.as_mut() {
            f(&mut self.system, time, dt);
        }
        self.realtime.spin(dt)
    }

    /// OnWriteOutput: the frame of the coupling bodies.
    fn on_write_output(&mut self, frame: usize, time: f64, db: &mut OutputDb) -> Result<(), Error> {
        db.write(frame, time, &[&self.output_components()], &[])
            .map_err(|_| Error::Solver)
    }

    /// The gravity of the cables is fixed.
    fn supports_gravity(&self) -> bool {
        self.fea.is_none()
    }
    /// GetSolverGravity, in m/s².
    fn gravity(&mut self) -> Vec3 {
        self.system.gravity
    }
    /// SetSolverGravity.
    fn set_gravity(&mut self, gravity: Vec3) {
        self.system.gravity = gravity;
    }
    /// GetNumFsiBodies.
    fn fsi_bodies(&self) -> usize {
        self.bodies.len()
    }

    /// OnReadDataAM: the self blocks become the baseline plus the received
    /// increments, both about the reference points, shifted to the reference
    /// origins. The baseline never changes, so a repeated window starts from
    /// it again. Increments that are not finite fail the next step.
    fn on_read_added_mass(&mut self, blocks: &[Block]) {
        let n6 = 6 * self.bodies.len();
        let hydro = &mut self.hydro;
        let updated = hydro.load.as_mut().is_some_and(|load| {
            let own: Vec<Matrix6> = blocks
                .iter()
                .enumerate()
                .zip(&hydro.shifts)
                .map(|((i, block), shift)| {
                    let mut sum = *block;
                    if let Some(baseline) = hydro.blocks.as_ref().and_then(|b| b.get(i)) {
                        for (r, line) in sum.iter_mut().enumerate() {
                            for (c, v) in line.iter_mut().enumerate() {
                                *v += baseline[r * n6 + 6 * i + c];
                            }
                        }
                    }
                    shift_self_block(&sum, shift)
                })
                .collect();
            load.update_self_blocks(&own).is_ok()
        });
        self.rejected_increments = !updated;
    }
}
