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
//! Not ported: FEA meshes (`AddCouplingFEAMesh`, `FEA_MESH_NODES`), the
//! hydrodynamic added mass (`SetAddedMassBlocks`, dynamic added mass), the
//! YAML model constructor, soft real time and output. A configuration that
//! needs them is rejected at initialization.
use super::{Adapter, DataType, Error, MeshType, Participant, Solver};
use crate::math::{Frame, Vec3};
use crate::physics::System;

/// Most coupling bodies, and most points on one body.
pub const MAX_BODIES: usize = 4096;
pub const MAX_POINTS: usize = 1 << 20;

/// `BeforeStepDynamicsCallback` and `AfterStepDynamicsCallback`: called with
/// the system, the step start time and the step size, in seconds.
pub type StepCallback = Box<dyn FnMut(&mut System, f64, f64)>;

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

/// Checkpoint of `ChPreciceAdapterMbs`.
#[derive(Debug, Clone, PartialEq)]
struct Checkpoint {
    time: f64,
    x: Vec<f64>,
    v: Vec<f64>,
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
                // No FEA mesh is coupled (the C++ asserts one), and
                // FEA_MESH_POINTS is not implemented in C++ either.
                MeshType::FeaMeshNodes | MeshType::FeaMeshPoints => return Err(Error::Interface),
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
        for mesh in adapter.mesh_names() {
            let kind = adapter.mesh_type(mesh);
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

    /// The values of one write block of WriteBodyRefData or WriteBodyMeshData.
    fn values(&self, kind: MeshType, data: DataType, dim: usize) -> Vec<f64> {
        let mut out = Vec::new();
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
        if adapter.configuration().added_mass {
            return Err(Error::AddedMass);
        }
        let meshes = self.validate(adapter)?;
        let checkpoint = self.gather()?;
        for (mesh, vertices) in &meshes {
            adapter.register_mesh(mesh, vertices)?;
        }
        self.checkpoint = Some(checkpoint);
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
            if !matches!(kind, MeshType::RigidBodyRefs | MeshType::RigidBodyPoints) {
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
        let c = self.checkpoint.as_ref().ok_or(Error::State)?;
        if c.time != time {
            return Err(Error::Solver);
        }
        self.system
            .state_scatter(&c.x, &c.v, c.time)
            .map_err(|_| Error::Solver)?;
        self.updated_gravity = Some(self.system.gravity);
        Ok(())
    }

    /// OnWriteCheckpoint: gather the state at `time`.
    fn on_write_checkpoint(&mut self, time: f64) -> Result<(), Error> {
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
        if time != self.system.time() {
            return Err(Error::Solver);
        }
        if let Some(f) = self.before.as_mut() {
            f(&mut self.system, time, dt);
        }
        let requested = self.system.gravity;
        if self.compiled_quirks {
            self.system.gravity = self.updated_gravity.unwrap_or(requested);
        }
        let result = self.system.step(dt);
        self.system.gravity = requested;
        result.map_err(|_| Error::Solver)?;
        self.updated_gravity = Some(requested);
        if let Some(f) = self.after.as_mut() {
            f(&mut self.system, time, dt);
        }
        Ok(())
    }

    fn supports_gravity(&self) -> bool {
        true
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
}
