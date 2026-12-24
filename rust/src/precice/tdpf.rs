//! ChPreciceAdapterTdpf: the potential-flow hydrodynamics of
//! `ChFsiFluidSystemTDPF` ([HydroModel]) as the participant of a preCICE
//! coupling.
//!
//! The participant reads the states of rigid bodies at their reference
//! frames (`RIGID_BODY_REFS`: positions, rotation vectors, linear and angular
//! velocities in world axes), evaluates the hydrodynamic loads at the start
//! of each step and writes the forces and moments. A block the coupling does
//! not provide keeps its default (zero, identity rotation) at every read,
//! as `FsiBodyState` does. A dynamic added-mass exchange sends zero
//! increments: the receiving participant holds the constant
//! infinite-frequency added mass ([HydroModel::added_mass]) as its baseline.
//!
//! [Tdpf::from_yaml] is the constructor from a YAML model. Output frames are
//! empty, as in the C++.
//!
//! Units: m, s, rad, N, N m, kg.
//!
//! Like the C++, there are no checkpoints (an implicit window ends the run),
//! no point meshes and no FEA meshes.
use super::{Adapter, Block, DataType, Error, MeshType, OutputDb, Participant, Solver};
use crate::math::{Frame, Quat, Vec3};
use crate::mbs_yaml::tdpf::TdpfVisual;
use crate::tdpf::hydro::{BodyForce, BodyState, HydroModel};

/// ChPreciceAdapterTdpf over a [HydroModel]. Use it as the [Solver] of an
/// [Adapter] that holds the coupling meshes.
#[derive(Debug, Clone)]
pub struct Tdpf {
    model: HydroModel,
    /// Initial reference frames of the coupling bodies (AddCouplingBody).
    frames: Vec<Frame>,
    states: Vec<BodyState>,
    forces: Vec<BodyForce>,
    /// `ChFsiFluidSystem::GetSimTime` in s.
    time: f64,
    /// The states were loaded since the last evaluation (m_state_refreshed).
    refreshed: bool,
    initialized: bool,
    visual: TdpfVisual,
}

impl Tdpf {
    /// `ChPreciceAdapterTdpf(config, sysTDPF, time_step)`: the fluid system is
    /// the hydrodynamic model; its body count is the number of coupling bodies.
    pub fn new(model: HydroModel) -> Self {
        Self {
            model,
            frames: Vec::new(),
            states: Vec::new(),
            forces: Vec::new(),
            time: 0.,
            refreshed: false,
            initialized: false,
            visual: TdpfVisual::default(),
        }
    }

    /// GetFluidSystemTDPF.
    pub fn model(&self) -> &HydroModel {
        &self.model
    }
    /// `m_visTDPF_settings`: the settings of the water surface for the
    /// run-time visualization (`ChTdpfVisualizationVSG::Settings`); the
    /// solver does not use them.
    pub fn visualization_settings(&self) -> &TdpfVisual {
        &self.visual
    }
    pub fn set_visualization_settings(&mut self, settings: TdpfVisual) {
        self.visual = settings;
    }
    /// GetNumFsiBodies.
    pub fn num_bodies(&self) -> usize {
        self.frames.len()
    }
    /// The simulation time of the fluid system, in s.
    pub fn time(&self) -> f64 {
        self.time
    }
    /// The body states of the last read (`LoadSolidStates`), in world axes
    /// (m, m/s, rad/s); the initial frames at rest before the first read.
    pub fn states(&self) -> &[BodyState] {
        &self.states
    }
    /// The loads of the last evaluation per body (N, N m), zero before.
    pub fn forces(&self) -> &[BodyForce] {
        &self.forces
    }

    /// AddCouplingBody: a body with its initial reference frame, before
    /// initialization and at most as many as the model has bodies. A
    /// non-finite frame is rejected with the state unchanged.
    pub fn add_coupling_body(&mut self, frame: Frame) -> Result<(), Error> {
        let unit = (frame.rotation.norm() - 1.).abs() <= 1e-12;
        if self.initialized
            || self.frames.len() >= self.model.bodies()
            || !frame.position.is_finite()
            || !frame.rotation.is_finite()
            || !unit
        {
            return Err(Error::InvalidInput);
        }
        self.frames.push(frame);
        Ok(())
    }

    fn check_data(read: bool, data: DataType, dim: usize) -> bool {
        use DataType as D;
        match (read, data) {
            (true, D::Positions | D::Rotations | D::LinearVelocities | D::AngularVelocities) => {
                dim == 3
            }
            (false, D::Forces | D::Torques) => dim == 3,
            _ => false,
        }
    }

    fn validate<P: Participant>(
        &self,
        adapter: &Adapter<P>,
    ) -> Result<Vec<(String, Vec<Vec3>)>, Error> {
        let mut meshes = Vec::new();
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
                    // GENERIC passes the C++ checks and throws at the first
                    // exchange on a reference mesh; it is inert on a generic one.
                    let generic = t == DataType::Generic && kind == MeshType::Generic;
                    if !generic && !Self::check_data(read, t, d) {
                        return Err(Error::Interface);
                    }
                }
            }
            let vertices = match kind {
                MeshType::Generic => Vec::new(),
                MeshType::RigidBodyRefs => self.frames.iter().map(|f| f.position).collect(),
                // The C++ coupling bodies have no points (its assertion
                // fails), and FEA meshes are not implemented.
                _ => return Err(Error::Interface),
            };
            meshes.push((mesh.to_owned(), vertices));
        }
        Ok(meshes)
    }

    fn initial_states(&self) -> Vec<BodyState> {
        self.frames
            .iter()
            .map(|f| BodyState {
                position: f.position,
                rotation: f.rotation,
                ..BodyState::default()
            })
            .collect()
    }
}

fn read3(values: &[f64]) -> Vec3 {
    Vec3::new(values[0], values[1], values[2])
}

impl<P: Participant> Solver<P> for Tdpf {
    /// InitializeParticipant with the fluid initialized on the initial frames.
    fn initialize(&mut self, adapter: &mut Adapter<P>) -> Result<(), Error> {
        if self.initialized {
            return Err(Error::State);
        }
        if self.frames.len() != self.model.bodies() {
            return Err(Error::InvalidInput);
        }
        let meshes = self.validate(adapter)?;
        for (mesh, vertices) in &meshes {
            adapter.register_mesh(mesh, vertices)?;
        }
        self.states = self.initial_states();
        self.forces = vec![BodyForce::default(); self.frames.len()];
        self.refreshed = true;
        self.initialized = true;
        Ok(())
    }

    /// OnReadData: the states of each reference mesh (ReadBodyRefData).
    fn on_read_data(&mut self, adapter: &Adapter<P>) {
        for mesh in adapter.mesh_names() {
            if adapter.mesh_type(mesh) != Some(MeshType::RigidBodyRefs) {
                continue;
            }
            let mut states = vec![BodyState::default(); self.frames.len()];
            for s in states.iter_mut() {
                s.rotation = Quat::IDENTITY;
            }
            for data in adapter.read_names(mesh) {
                if adapter.data_used(mesh, data) != Some(true) {
                    continue;
                }
                let (Some(t), Some(values)) = (
                    adapter.data_type(mesh, data),
                    adapter.data_block(mesh, data),
                ) else {
                    continue;
                };
                for (s, v) in states.iter_mut().zip(values.as_chunks::<3>().0) {
                    let v = read3(v);
                    match t {
                        DataType::Positions => s.position = v,
                        DataType::Rotations => {
                            s.rotation = Quat::from_rotation_vector(v).unwrap_or(Quat::IDENTITY)
                        }
                        DataType::LinearVelocities => s.velocity = v,
                        DataType::AngularVelocities => s.angular_velocity = v,
                        _ => {}
                    }
                }
            }
            self.states = states;
            self.refreshed = true;
        }
    }

    /// OnWriteData: the loads of the last evaluation (WriteBodyRefData).
    fn on_write_data(&mut self, adapter: &mut Adapter<P>) -> Result<(), Error> {
        let mut blocks = Vec::new();
        for mesh in adapter.mesh_names() {
            if adapter.mesh_type(mesh) != Some(MeshType::RigidBodyRefs) {
                continue;
            }
            for data in adapter.write_names(mesh) {
                if adapter.data_used(mesh, data) != Some(true) {
                    continue;
                }
                let t = adapter.data_type(mesh, data).ok_or(Error::State)?;
                let values: Vec<f64> = self
                    .forces
                    .iter()
                    .flat_map(|f| {
                        let v = if t == DataType::Torques {
                            f.torque
                        } else {
                            f.force
                        };
                        [v.x, v.y, v.z]
                    })
                    .collect();
                blocks.push((mesh.to_owned(), data.clone(), values));
            }
        }
        for (mesh, data, values) in blocks {
            adapter.set_data_block(&mesh, &data, &values)?;
        }
        Ok(())
    }

    /// The TDPF fluid has no checkpoints: the C++ throws.
    fn on_read_checkpoint(&mut self, _time: f64) -> Result<(), Error> {
        Err(Error::Solver)
    }
    fn on_write_checkpoint(&mut self, _time: f64) -> Result<(), Error> {
        Err(Error::Solver)
    }

    /// AdvanceParticipant: one evaluation of the loads at the step start.
    /// A start time other than the fluid time, states not refreshed since
    /// the last evaluation or a rejected evaluation end the run, as the C++
    /// throws.
    fn advance(&mut self, time: f64, dt: f64) -> Result<(), Error> {
        if time != self.time || !self.refreshed {
            return Err(Error::Solver);
        }
        // OnDoStepDynamics(time, step): the state-space radiation integrates
        // a first evaluation over the coupling step.
        if !(dt > 0. && dt.is_finite()) {
            return Err(Error::Solver);
        }
        let (forces, pending) = self
            .model
            .prepare(&self.states, time, Some(dt))
            .ok_or(Error::Solver)?;
        self.model.commit(pending);
        self.forces = forces;
        self.refreshed = false;
        self.time += dt;
        Ok(())
    }

    /// OnWriteOutput: the C++ body is empty (`//// TODO`,
    /// ChPreciceAdapterTdpf.cpp:511), so an output frame is counted and
    /// nothing is written to the database.
    fn on_write_output(
        &mut self,
        _frame: usize,
        _time: f64,
        _db: &mut OutputDb,
    ) -> Result<(), Error> {
        Ok(())
    }

    fn fsi_bodies(&self) -> usize {
        self.frames.len()
    }

    /// OnWriteDataAM: the count is checked by the adapter and the zeroed
    /// blocks are sent unchanged (no increment to the baseline).
    fn on_write_added_mass(&mut self, _blocks: &mut [Block]) {}
}
