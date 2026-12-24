//! ChPreciceAdapterSph: an SPH fluid ([SphFluid]) as the participant of a
//! preCICE coupling.
//!
//! The participant reads the states of rigid bodies at their reference
//! frames (`RIGID_BODY_REFS`: positions, rotation vectors, velocities and
//! accelerations in world axes) and of the nodes of cable meshes
//! (`FEA_MESH_NODES`: positions, velocities, accelerations), steps the fluid
//! and writes the loads on them. States that the coupling does not provide
//! keep their last value, at first the initial one. The fluid moves the solids only
//! through these states: a cable mesh is known by its nodes and segments,
//! and its elements are never integrated here.
//!
//! Units: m, s, rad, N, N m.
//!
//! As in the C++, there are no checkpoints (an implicit window ends the
//! run), no point meshes, and output frames are empty.
use super::{Adapter, DataType, Error, MeshType, OutputDb, Participant, Solver};
use crate::bce::CablePattern;
use crate::math::{Frame, Quat, Vec3};
use crate::sph::problem::Shape;

/// Most coupling bodies, cable meshes, and nodes or segments of one mesh.
pub const MAX_SOLIDS: usize = 4096;
pub const MAX_NODES: usize = 1 << 16;

/// `FsiBodyState`: position and rotation of the reference frame, its
/// velocity and acceleration, and the angular velocity and acceleration, all
/// in world axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyMotion {
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    pub acceleration: Vec3,
    pub angular_acceleration: Vec3,
}

impl BodyMotion {
    /// A body at rest at `frame`.
    pub fn at_rest(frame: Frame) -> Self {
        Self {
            position: frame.position,
            rotation: frame.rotation,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            acceleration: Vec3::ZERO,
            angular_acceleration: Vec3::ZERO,
        }
    }
}

/// `FsiMeshState` of one cable mesh: per node, in world axes.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NodeMotion {
    pub positions: Vec<Vec3>,
    pub velocities: Vec<Vec3>,
    pub accelerations: Vec<Vec3>,
}

/// The markers of a coupling body, in its reference frame (m).
#[derive(Clone, Debug, PartialEq)]
pub enum BodyMarkers {
    /// Markers inside the primitives of a `ChBodyGeometry`.
    Shapes(Vec<Shape>),
    /// The given markers.
    Points(Vec<Vec3>),
}

/// The 1-D mesh of `AddCouplingFEAMesh`.
#[derive(Clone, Debug, PartialEq)]
pub struct CableMesh {
    pub name: String,
    /// Initial node positions (m).
    pub nodes: Vec<Vec3>,
    /// Node indexes of each segment, from 0.
    pub segments: Vec<[usize; 2]>,
    pub pattern: CablePattern,
    pub remove_center: bool,
    /// Remove the particles that the mesh covers.
    pub check_embedded: bool,
}

/// What an SPH fluid gives the adapter (`ChFsiProblemSPH` and
/// `ChFsiFluidSystemSPH`). A refused call leaves the fluid unchanged.
pub trait SphFluid {
    /// `AddRigidBody` with the embedded check, before [SphFluid::start].
    fn add_body(&mut self, frame: Frame, markers: &BodyMarkers) -> Result<(), Error>;
    /// `SetBcePattern1D` and `AddFeaMesh`, before [SphFluid::start].
    fn add_mesh(&mut self, mesh: &CableMesh) -> Result<(), Error>;
    /// `UseNodeDirections`: whether the cables curve along averaged node
    /// directions.
    fn use_node_directions(&mut self, average: bool) -> Result<(), Error>;
    /// `Initialize`, once all solids are added.
    fn start(&mut self) -> Result<(), Error>;
    /// `GetSimTime`, in s.
    fn time(&self) -> f64;
    /// `LoadSolidStates`: the bodies and meshes in the order they were added.
    fn load_states(&mut self, bodies: &[BodyMotion], meshes: &[NodeMotion]) -> Result<(), Error>;
    /// `DoStepDynamics` by `dt` seconds.
    fn step(&mut self, dt: f64) -> Result<(), Error>;
    /// `StoreSolidForces` for body `body`: force (N) and torque about the
    /// reference origin (N m) in world axes; `None` before the first step.
    fn body_load(&self, body: usize) -> Option<(Vec3, Vec3)>;
    /// The forces (N) on the nodes of mesh `mesh`; `None` before the first
    /// step.
    fn node_forces(&self, mesh: usize) -> Option<Vec<Vec3>>;
    /// `GetGravitationalAcceleration` (m/s²).
    fn gravity(&self) -> Vec3;
    /// `SetGravitationalAcceleration`; false for a refused vector.
    fn set_gravity(&mut self, gravity: Vec3) -> bool;
    /// Whether the gravity can change during a run. A frame acceleration of
    /// the adapter is refused at initialization otherwise.
    fn supports_gravity(&self) -> bool {
        true
    }
}

/// ChPreciceAdapterSph over an [SphFluid]. Use it as the [Solver] of an
/// [Adapter] that holds the coupling meshes.
#[derive(Clone, Debug)]
pub struct Sph<F> {
    fluid: F,
    time_step: f64,
    /// Initial reference frames of the coupling bodies.
    frames: Vec<Frame>,
    meshes: Vec<CableMesh>,
    bodies: Vec<BodyMotion>,
    nodes: Vec<NodeMotion>,
    initialized: bool,
    rejected_states: bool,
}

impl<F: SphFluid> Sph<F> {
    /// `ChPreciceAdapterSph(config, sysSPH, time_step)`: the fluid takes
    /// steps of at most `time_step` seconds, a finite positive number.
    pub fn new(fluid: F, time_step: f64) -> Result<Self, Error> {
        if !(time_step > 0. && time_step.is_finite()) {
            return Err(Error::InvalidInput);
        }
        Ok(Self {
            fluid,
            time_step,
            frames: Vec::new(),
            meshes: Vec::new(),
            bodies: Vec::new(),
            nodes: Vec::new(),
            initialized: false,
            rejected_states: false,
        })
    }

    pub fn fluid(&self) -> &F {
        &self.fluid
    }
    pub fn time_step(&self) -> f64 {
        self.time_step
    }
    /// GetNumFsiBodies.
    pub fn num_bodies(&self) -> usize {
        self.frames.len()
    }
    /// The cable meshes of [Sph::add_coupling_mesh].
    pub fn coupling_meshes(&self) -> &[CableMesh] {
        &self.meshes
    }
    /// The states last handed to the fluid (`m_body_states`,
    /// `m_mesh1D_states`); empty before initialization.
    pub fn states(&self) -> (&[BodyMotion], &[NodeMotion]) {
        (&self.bodies, &self.nodes)
    }

    /// `AddCouplingBody`: a body at `frame` with its markers, before
    /// initialization. A frame that is not finite with a unit rotation, no
    /// marker or shape, a nonfinite point, too many bodies, or a body that
    /// the fluid refuses is rejected with the state unchanged.
    pub fn add_coupling_body(&mut self, frame: Frame, markers: &BodyMarkers) -> Result<(), Error> {
        let usable = match markers {
            BodyMarkers::Shapes(shapes) => !shapes.is_empty(),
            BodyMarkers::Points(points) => {
                !points.is_empty() && points.iter().all(|p| p.is_finite())
            }
        };
        let unit = (frame.rotation.norm() - 1.).abs() <= 1e-12;
        if self.initialized
            || self.frames.len() >= MAX_SOLIDS
            || !frame.position.is_finite()
            || !unit
            || !usable
        {
            return Err(Error::InvalidInput);
        }
        self.fluid.add_body(frame, markers)?;
        self.frames.push(frame);
        Ok(())
    }

    /// `AddCouplingFEAMesh`: a cable mesh, before initialization. Rejected
    /// with the state unchanged: no segment, a segment with an unknown node
    /// or with one node twice, a node on no segment, a segment of zero
    /// length, nonfinite nodes, too many entries, or a mesh that the fluid
    /// refuses.
    pub fn add_coupling_mesh(&mut self, mesh: CableMesh) -> Result<(), Error> {
        let n = mesh.nodes.len();
        let mut used = vec![false; n];
        let valid = mesh.segments.iter().all(|&[a, b]| {
            let ok = a < n && b < n && a != b && mesh.nodes[a] != mesh.nodes[b];
            if ok {
                (used[a], used[b]) = (true, true);
            }
            ok
        });
        if self.initialized
            || self.meshes.len() >= MAX_SOLIDS
            || n > MAX_NODES
            || mesh.segments.len() > MAX_NODES
            || mesh.segments.is_empty()
            || !mesh.nodes.iter().all(|p| p.is_finite())
            || !valid
            || !used.iter().all(|u| *u)
        {
            return Err(Error::InvalidInput);
        }
        self.fluid.add_mesh(&mesh)?;
        self.meshes.push(mesh);
        Ok(())
    }

    /// `UseNodeDirections` for all cable meshes: `NONE` or `AVERAGE`.
    pub fn use_node_directions(&mut self, average: bool) -> Result<(), Error> {
        if self.initialized {
            return Err(Error::InvalidInput);
        }
        self.fluid.use_node_directions(average)
    }

    /// `ChFsiProblemSPH::Initialize`, after the solids are added.
    pub fn start(&mut self) -> Result<(), Error> {
        self.fluid.start()
    }

    /// The checks of InitializeParticipant on one data block of a 3-D mesh.
    fn check_data(kind: MeshType, read: bool, data: DataType, dim: usize) -> bool {
        use DataType as D;
        let nodes = kind == MeshType::FeaMeshNodes;
        dim == 3
            && match (read, data) {
                (true, D::Positions | D::LinearVelocities | D::LinearAccelerations) => true,
                (true, D::Rotations | D::AngularVelocities | D::AngularAccelerations) => !nodes,
                (false, D::Forces) => true,
                (false, D::Torques) => !nodes,
                _ => false,
            }
    }

    fn validate<P: Participant>(
        &self,
        adapter: &Adapter<P>,
    ) -> Result<Vec<(String, Vec<Vec3>)>, Error> {
        let mut out = Vec::new();
        for mesh in adapter.mesh_names() {
            if adapter.mesh_dimensions(mesh) != Some(3) {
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
                    // GENERIC data pass the C++ checks and are inert on a
                    // generic mesh; elsewhere the first exchange throws.
                    let generic = t == DataType::Generic && kind == MeshType::Generic;
                    if !generic && !Self::check_data(kind, read, t, d) {
                        return Err(Error::Interface);
                    }
                }
            }
            let vertices = match kind {
                MeshType::Generic => Vec::new(),
                MeshType::RigidBodyRefs => self.frames.iter().map(|f| f.position).collect(),
                MeshType::FeaMeshNodes if !self.meshes.is_empty() => {
                    self.meshes.iter().flat_map(|m| m.nodes.clone()).collect()
                }
                // Point meshes: the first exchange of the C++ throws
                // (ReadBodyMeshData, WriteBodyMeshData).
                _ => return Err(Error::Interface),
            };
            out.push((mesh.to_owned(), vertices));
        }
        Ok(out)
    }

    /// ReadBodyRefData and ReadFeaNodeData: one block into the kept states.
    fn read_block(&mut self, kind: MeshType, data: DataType, values: &[f64]) {
        let mut vectors = values
            .as_chunks::<3>()
            .0
            .iter()
            .map(|v| Vec3::new(v[0], v[1], v[2]));
        if kind == MeshType::RigidBodyRefs {
            for (b, v) in self.bodies.iter_mut().zip(vectors) {
                match data {
                    DataType::Positions => b.position = v,
                    DataType::Rotations => {
                        b.rotation = Quat::from_rotation_vector(v).unwrap_or(Quat::IDENTITY)
                    }
                    DataType::LinearVelocities => b.velocity = v,
                    DataType::AngularVelocities => b.angular_velocity = v,
                    DataType::LinearAccelerations => b.acceleration = v,
                    DataType::AngularAccelerations => b.angular_acceleration = v,
                    _ => {}
                }
            }
            return;
        }
        for mesh in &mut self.nodes {
            let slots = match data {
                DataType::Positions => &mut mesh.positions,
                DataType::LinearVelocities => &mut mesh.velocities,
                DataType::LinearAccelerations => &mut mesh.accelerations,
                _ => return,
            };
            for (slot, v) in slots.iter_mut().zip(&mut vectors) {
                *slot = v;
            }
        }
    }

    /// WriteBodyRefData and WriteFeaNodeData: zero loads before the first
    /// step.
    fn loads(&self, kind: MeshType, data: DataType) -> Vec<f64> {
        let vectors: Vec<Vec3> = if kind == MeshType::RigidBodyRefs {
            (0..self.frames.len())
                .map(|i| {
                    let (force, torque) = self.fluid.body_load(i).unwrap_or_default();
                    if data == DataType::Torques {
                        torque
                    } else {
                        force
                    }
                })
                .collect()
        } else {
            let meshes = self.meshes.iter().enumerate();
            meshes
                .flat_map(|(i, m)| {
                    self.fluid
                        .node_forces(i)
                        .unwrap_or_else(|| vec![Vec3::ZERO; m.nodes.len()])
                })
                .collect()
        };
        super::vertices_to_data(&vectors)
    }
}

impl<P: Participant, F: SphFluid> Solver<P> for Sph<F> {
    /// InitializeParticipant: the checks on every used block, the vertices
    /// and the states of the solids at their initial pose, at rest.
    fn initialize(&mut self, adapter: &mut Adapter<P>) -> Result<(), Error> {
        if self.initialized {
            return Err(Error::State);
        }
        let meshes = self.validate(adapter)?;
        for (mesh, vertices) in &meshes {
            adapter.register_mesh(mesh, vertices)?;
        }
        self.bodies = self
            .frames
            .iter()
            .map(|f| BodyMotion::at_rest(*f))
            .collect();
        self.nodes = self
            .meshes
            .iter()
            .map(|m| NodeMotion {
                positions: m.nodes.clone(),
                velocities: vec![Vec3::ZERO; m.nodes.len()],
                accelerations: vec![Vec3::ZERO; m.nodes.len()],
            })
            .collect();
        self.initialized = true;
        Ok(())
    }

    /// OnReadData: the received blocks, then all states to the fluid
    /// (LoadSolidStates). States that the fluid refuses fail the next step.
    fn on_read_data(&mut self, adapter: &Adapter<P>) {
        for mesh in adapter.mesh_names() {
            let Some(kind) = adapter.mesh_type(mesh) else {
                continue;
            };
            if !matches!(kind, MeshType::RigidBodyRefs | MeshType::FeaMeshNodes) {
                continue;
            }
            for data in adapter.read_names(mesh) {
                if adapter.data_used(mesh, data) != Some(true) {
                    continue;
                }
                if let (Some(t), Some(values)) = (
                    adapter.data_type(mesh, data),
                    adapter.data_block(mesh, data),
                ) {
                    self.read_block(kind, t, values);
                }
            }
        }
        self.rejected_states = self.fluid.load_states(&self.bodies, &self.nodes).is_err();
    }

    /// OnWriteData: the loads of the last step.
    fn on_write_data(&mut self, adapter: &mut Adapter<P>) -> Result<(), Error> {
        let mut blocks = Vec::new();
        for mesh in adapter.mesh_names() {
            let kind = adapter.mesh_type(mesh).ok_or(Error::State)?;
            if !matches!(kind, MeshType::RigidBodyRefs | MeshType::FeaMeshNodes) {
                continue;
            }
            for data in adapter.write_names(mesh) {
                if adapter.data_used(mesh, data) == Some(true) {
                    let t = adapter.data_type(mesh, data).ok_or(Error::State)?;
                    blocks.push((mesh.to_owned(), data.clone(), self.loads(kind, t)));
                }
            }
        }
        for (mesh, data, values) in blocks {
            adapter.set_data_block(&mesh, &data, &values)?;
        }
        Ok(())
    }

    /// The SPH fluid has no checkpoints: the C++ throws.
    fn on_read_checkpoint(&mut self, _time: f64) -> Result<(), Error> {
        Err(Error::Solver)
    }
    fn on_write_checkpoint(&mut self, _time: f64) -> Result<(), Error> {
        Err(Error::Solver)
    }

    /// GetSolverTimeStep.
    fn time_step(&self, max: f64) -> f64 {
        self.time_step.min(max)
    }

    /// AdvanceParticipant: one step of the fluid from `time`, which must be
    /// the time of the fluid, as in the C++.
    fn advance(&mut self, time: f64, dt: f64) -> Result<(), Error> {
        if time != self.fluid.time() || self.rejected_states {
            return Err(Error::Solver);
        }
        self.fluid.step(dt)
    }

    fn supports_gravity(&self) -> bool {
        self.fluid.supports_gravity()
    }
    /// GetSolverGravity, in m/s².
    fn gravity(&mut self) -> Vec3 {
        self.fluid.gravity()
    }
    /// SetSolverGravity. A fluid that refuses it fails the next step.
    fn set_gravity(&mut self, gravity: Vec3) {
        if !self.fluid.set_gravity(gravity) {
            self.rejected_states = true;
        }
    }
    /// GetNumFsiBodies.
    fn fsi_bodies(&self) -> usize {
        self.frames.len()
    }
    /// OnWriteOutput: the C++ body is empty (`//// TODO`), so the frame is
    /// counted and nothing is written.
    fn on_write_output(
        &mut self,
        _frame: usize,
        _time: f64,
        _db: &mut OutputDb,
    ) -> Result<(), Error> {
        Ok(())
    }
}
