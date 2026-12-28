//! The co-simulation nodes: `ChVehicleCosimWheeledMBSNode`,
//! `ChVehicleCosimTrackedMBSNode`, `ChVehicleCosimTireNode`,
//! `ChVehicleCosimTerrainNode` and `ChVehicleCosimOtherNode`. Each node owns
//! the message exchange of its C++ base class; the physics of a derived class
//! (rig, vehicle, tire or terrain model) sits behind a trait.

use super::dbp::{DbpRig, RampToConstant};
use super::geometry::{CosimGeometry, GeometryReader};
use super::message::{Count, Datatype, Message, Want};
use super::{
    tire_node_rank, BodyState, Census, CosimError, Input, InterfaceType, MeshContact, MeshState,
    NodeType, Op, Participant, Rank, Script, TerrainForce, MBS_NODE_RANK, TERRAIN_NODE_RANK,
};
use crate::driver::{DataDriver, DriverInputs};
use crate::math::Vec3;

fn doubles(m: &Message) -> Vec<f64> {
    m.as_doubles().unwrap_or_default()
}

fn vec3s(d: &[f64]) -> Vec<Vec3> {
    d.as_chunks::<3>()
        .0
        .iter()
        .map(|c| Vec3::new(c[0], c[1], c[2]))
        .collect()
}

fn flat(v: &[Vec3]) -> Vec<f64> {
    v.iter().flat_map(|p| [p.x, p.y, p.z]).collect()
}

fn int(n: usize) -> Result<i32, CosimError> {
    i32::try_from(n).map_err(|_| CosimError::Invalid("count exceeds an MPI int"))
}

/// Count shoes without allocating the force or state buffers. Each MPI message
/// must fit an int, including the largest one (13 state doubles per shoe).
pub fn track_shoe_count(tracks: &[usize]) -> Result<i32, CosimError> {
    tracks
        .iter()
        .try_fold(0usize, |total, &count| total.checked_add(count))
        .filter(|&total| total > 0 && total <= i32::MAX as usize / 13)
        .map(|total| total as i32)
        .ok_or(CosimError::Invalid("invalid track shoe count"))
}

/// The count of a path or object list, sent as an int. Chrono reads the path
/// count into an `unsigned int`, so a negative value is an error here.
fn list_count(m: &Message) -> Result<usize, CosimError> {
    let n = m.as_ints().unwrap_or_default()[0];
    usize::try_from(n)
        .ok()
        .filter(|&n| n <= i32::MAX as usize / 13)
        .ok_or(CosimError::Invalid("invalid list count"))
}

/// Most substeps in one advance of an MBS node: 2^20.
pub const MAX_SUBSTEPS: usize = 1 << 20;

/// Most substeps in one advance of a node whose step solves a finite element mesh or an SPH soil: 2^12. Such a step
/// takes milliseconds, so that the 2^20 of [MAX_SUBSTEPS] would hold the caller for hours.
pub const MAX_HEAVY_SUBSTEPS: usize = 1 << 12;

/// [substeps] of a node with heavy steps, at most [MAX_HEAVY_SUBSTEPS].
pub fn heavy_substeps(step_size: f64, max_step: f64) -> Result<Vec<f64>, CosimError> {
    let too_many = CosimError::Invalid("more than 2^12 substeps in one step");
    if step_size / max_step > MAX_HEAVY_SUBSTEPS as f64 {
        return Err(too_many);
    }
    let steps = substeps(step_size, max_step)?;
    if steps.len() > MAX_HEAVY_SUBSTEPS {
        return Err(too_many);
    }
    Ok(steps)
}

/// Advance in substeps of at most `max_step`, as the MBS and Chrono terrain
/// nodes do: `h = min(max_step, step - t)` until `t >= step`. Both steps must
/// be positive, and more than [MAX_SUBSTEPS] substeps is an error: the C++
/// loop never ends once `t + h` rounds to `t`.
pub fn substeps(step_size: f64, max_step: f64) -> Result<Vec<f64>, CosimError> {
    check_step(step_size)?;
    check_step(max_step)?;
    let too_many = CosimError::Invalid("more than 2^20 substeps in one step");
    if step_size / max_step > MAX_SUBSTEPS as f64 {
        return Err(too_many);
    }
    let mut out = Vec::new();
    let mut t = 0.;
    while t < step_size {
        if out.len() == MAX_SUBSTEPS {
            return Err(too_many);
        }
        let h = max_step.min(step_size - t);
        out.push(h);
        t += h;
    }
    Ok(out)
}

fn check_step(step_size: f64) -> Result<(), CosimError> {
    if step_size.is_finite() && step_size > 0. {
        Ok(())
    } else {
        Err(CosimError::Invalid("step size must be positive"))
    }
}

// ---------------------------------------------------------------------------

/// A `ChDriver` of a vehicle MBS node (`SetDriver`): `GetInputs`,
/// `Synchronize(time)` and `Advance(step)`. The node takes the inputs before
/// it synchronizes the driver, so they lag one step, as in the C++.
pub trait VehicleDriver: std::fmt::Debug + Send {
    /// `GetInputs`: the inputs of the last synchronization.
    fn inputs(&self) -> DriverInputs;
    /// `Synchronize(time)`, time in s.
    fn synchronize(&mut self, time: f64);
    /// `Advance(step)`, step in s; `ChDriver` does nothing.
    fn advance(&mut self, _step: f64) {}
    /// A copy, so that a node can step on a trial copy.
    fn clone_box(&self) -> Box<dyn VehicleDriver>;
}

impl Clone for Box<dyn VehicleDriver> {
    fn clone(&self) -> Self {
        self.clone_box()
    }
}

/// `ChDataDriver` as a [VehicleDriver]: `Synchronize(time)` samples the
/// [DataDriver] (held at the end values, linear in between) and `GetInputs`
/// returns that sample, zero before the first synchronization as `ChDriver`
/// starts.
#[derive(Clone, Debug)]
pub struct DataDriverInputs {
    data: DataDriver,
    last: DriverInputs,
}

impl DataDriverInputs {
    pub fn new(data: DataDriver) -> Self {
        Self {
            data,
            last: DriverInputs::default(),
        }
    }
}

impl VehicleDriver for DataDriverInputs {
    fn inputs(&self) -> DriverInputs {
        self.last
    }
    /// A non-finite time keeps the last inputs.
    fn synchronize(&mut self, time: f64) {
        if let Some(inputs) = self.data.sample(time) {
            self.last = inputs;
        }
    }
    fn clone_box(&self) -> Box<dyn VehicleDriver> {
        Box::new(self.clone())
    }
}

/// The multibody model behind a [WheeledMbsNode]: the virtual methods of
/// `ChVehicleCosimWheeledMBSNode` (rig, wheeled vehicle, Viper, Curiosity).
pub trait WheeledMbs {
    /// `InitializeMBS(terrain_size, terrain_height)`; the path, if any, is
    /// the list of Bezier points that the terrain node sent. Returns the number
    /// of spindles.
    fn initialize_mbs(
        &mut self,
        terrain_size: [f64; 2],
        terrain_height: f64,
        path: &[Vec3],
    ) -> Result<usize, CosimError>;
    fn spindle_state(&self, i: usize) -> BodyState;
    /// `GetSpindleLoad`, in kg.
    fn spindle_load(&self, i: usize) -> f64;
    /// `ApplyTireInfo`: mass (kg), radius and width (m) of each tire.
    fn apply_tire_info(&mut self, info: &[[f64; 3]]);
    /// `GetSpindleBody(i)->GetPos()`.
    fn spindle_position(&self, i: usize) -> Vec3;
    fn apply_spindle_force(&mut self, i: usize, force: &TerrainForce);
    /// `GetChassisBody()->GetPos()`.
    fn chassis_position(&self) -> Vec3;
    /// `GetChassisBody()->SetFixed(true)` after [Self::initialize_mbs]. A
    /// model that cannot hold its chassis refuses it.
    fn fix_chassis(&mut self) -> Result<(), CosimError> {
        Err(CosimError::Invalid("this model has no fixed chassis"))
    }
    /// `PreAdvance`, `DoStepDynamics(h)` and `PostAdvance`.
    fn advance(&mut self, h: f64) -> Result<(), CosimError>;
    /// Carrier speed (m/s) and raw drawbar pull (N) of an attached DBP rig.
    fn dbp_inputs(&self) -> (f64, f64) {
        (0., 0.)
    }
    /// `OnInitializeDBPRig` with the mechanism of `ChVehicleCosimDBPRig::Initialize`,
    /// after the rig took the tire radius. Models without a mechanism ignore it.
    fn initialize_dbp_rig(&mut self, _rig: &DbpRig) -> Result<(), CosimError> {
        Ok(())
    }
}

#[derive(Clone, Debug)]
enum MbsKey {
    Census,
    Dims,
    PathCount,
    Path,
    TireInfo(usize),
    Force(usize),
}

/// `ChVehicleCosimWheeledMBSNode` on rank 0.
pub struct WheeledMbsNode<P: WheeledMbs> {
    pub physics: P,
    /// Largest integration step (`SetStepSize`), in seconds.
    pub step_size: f64,
    pub dbp: Option<DbpRig>,
    /// `SetChassisFixed`: hold the chassis from the initialization on.
    pub chassis_fixed: bool,
    census: Option<Census>,
    dims: [f64; 3],
    path: Vec<Vec3>,
    spindles: usize,
    tire_info: Vec<[f64; 3]>,
    step: i32,
    script: Script<MbsKey>,
}

impl<P: WheeledMbs> WheeledMbsNode<P> {
    pub fn new(physics: P, step_size: f64) -> Option<Self> {
        check_step(step_size).ok()?;
        Some(Self {
            physics,
            step_size,
            dbp: None,
            chassis_fixed: false,
            census: None,
            dims: [0.; 3],
            path: Vec::new(),
            spindles: 0,
            tire_info: Vec::new(),
            step: 0,
            script: Script::default(),
        })
    }

    pub fn census(&self) -> Option<&Census> {
        self.census.as_ref()
    }

    /// Terrain height and patch length and width received at initialization.
    pub fn terrain_dims(&self) -> [f64; 3] {
        self.dims
    }

    pub fn path(&self) -> &[Vec3] {
        &self.path
    }

    pub fn tire_info(&self) -> &[[f64; 3]] {
        &self.tire_info
    }

    fn recv(&mut self, source: Rank, tag: i32, t: Datatype, n: usize, key: MbsKey) {
        self.script.recv(Want::new(source, tag, t, n), key);
    }

    fn after_path(&mut self) -> Result<(), CosimError> {
        let [h, x, y] = self.dims;
        let n = self.physics.initialize_mbs([x, y], h, &self.path)?;
        let tires = self.census.as_ref().map_or(0, |c| c.tire as usize);
        if n != tires {
            return Err(CosimError::Census(
                "number of TIRE nodes differs from number of spindles",
            ));
        }
        if self.chassis_fixed {
            self.physics.fix_chassis()?;
        }
        self.spindles = n;
        for i in 0..n {
            let p = self.physics.spindle_state(i).pos;
            let dest = tire_node_rank(i as u32);
            self.script
                .send(Message::doubles(0, dest, 0, &[p.x, p.y, p.z]));
        }
        if n == 0 {
            return self.after_tire_info();
        }
        for i in 0..n {
            self.recv(
                tire_node_rank(i as u32),
                0,
                Datatype::Double,
                3,
                MbsKey::TireInfo(i),
            );
        }
        Ok(())
    }

    fn after_tire_info(&mut self) -> Result<(), CosimError> {
        self.physics.apply_tire_info(&self.tire_info);
        let n = self.spindles;
        self.script
            .send(Message::ints(0, TERRAIN_NODE_RANK, 0, &[int(n)?]));
        let locations: Vec<Vec3> = (0..n).map(|i| self.physics.spindle_state(i).pos).collect();
        self.script
            .send(Message::doubles(0, TERRAIN_NODE_RANK, 0, &flat(&locations)));
        for i in 0..n {
            let load = self.physics.spindle_load(i);
            self.script
                .send(Message::doubles(0, tire_node_rank(i as u32), 0, &[load]));
        }
        if let Some(rig) = &mut self.dbp {
            // Chrono reads the radius of the first tire.
            let radius = self.tire_info.first().map_or(0., |t| t[1]);
            rig.initialize(radius, self.step_size)?;
            self.physics.initialize_dbp_rig(rig)?;
        }
        Ok(())
    }
}

impl<P: WheeledMbs> Participant for WheeledMbsNode<P> {
    fn rank(&self) -> Rank {
        MBS_NODE_RANK
    }

    fn node_type(&self) -> NodeType {
        NodeType::MbsWheeled
    }

    fn initialize(&mut self) -> Result<(), CosimError> {
        if !self.script.idle() || self.census.is_some() {
            return Err(CosimError::Phase("already initialized"));
        }
        self.script
            .gather(NodeType::MbsWheeled.code(), MbsKey::Census);
        Ok(())
    }

    fn synchronize(&mut self, step: i32, _time: f64) -> Result<(), CosimError> {
        if !self.script.idle() || self.census.is_none() {
            return Err(CosimError::Phase(
                "synchronize needs an initialized idle node",
            ));
        }
        self.step = step;
        self.sync_spindle(0);
        Ok(())
    }

    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        check_step(step_size)?;
        if !self.script.idle() {
            return Err(CosimError::Phase("advance during an exchange"));
        }
        for h in substeps(step_size, self.step_size)? {
            self.physics.advance(h)?;
            if let Some(rig) = &mut self.dbp {
                let (v, dbp) = self.physics.dbp_inputs();
                // Chrono passes the co-simulation step, not the substep.
                rig.advance(v, dbp);
            }
        }
        Ok(())
    }

    fn poll(&mut self) -> Option<Op> {
        self.script.poll()
    }

    fn deliver(&mut self, input: Input) -> Result<(), CosimError> {
        let key = self.script.take(&input)?;
        let result = self.handle(key, input);
        self.script.guard(result)
    }
}

impl<P: WheeledMbs> WheeledMbsNode<P> {
    fn handle(&mut self, key: MbsKey, input: Input) -> Result<(), CosimError> {
        let m = match input {
            Input::Message(m) => m,
            Input::Gathered(types) => {
                self.census = Some(Census::new(&types)?);
                self.recv(TERRAIN_NODE_RANK, 0, Datatype::Double, 3, MbsKey::Dims);
                return Ok(());
            }
        };
        match key {
            MbsKey::Census => {}
            MbsKey::Dims => {
                let d = doubles(&m);
                self.dims = [d[0], d[1], d[2]];
                self.recv(TERRAIN_NODE_RANK, 0, Datatype::Int, 1, MbsKey::PathCount);
            }
            MbsKey::PathCount => {
                let n = list_count(&m)?;
                if n > 0 {
                    self.recv(TERRAIN_NODE_RANK, 0, Datatype::Double, 3 * n, MbsKey::Path);
                } else {
                    self.after_path()?;
                }
            }
            MbsKey::Path => {
                self.path = vec3s(&doubles(&m));
                self.after_path()?;
            }
            MbsKey::TireInfo(i) => {
                let d = doubles(&m);
                self.tire_info.push([d[0], d[1], d[2]]);
                if i + 1 == self.spindles {
                    self.after_tire_info()?;
                }
            }
            MbsKey::Force(i) => {
                let mut force = TerrainForce::from_slice(&doubles(&m)).unwrap_or_default();
                force.point = self.physics.spindle_position(i);
                self.physics.apply_spindle_force(i, &force);
                self.sync_spindle(i + 1);
            }
        }
        Ok(())
    }
}

impl<P: WheeledMbs> WheeledMbsNode<P> {
    // Send the state of spindle i and wait for its force; after the last
    // spindle send the chassis position to the terrain.
    fn sync_spindle(&mut self, i: usize) {
        let tag = self.step;
        if i < self.spindles {
            let dest = tire_node_rank(i as u32);
            let state = self.physics.spindle_state(i).to_array();
            self.script.send(Message::doubles(0, dest, tag, &state));
            self.recv(dest, tag, Datatype::Double, 6, MbsKey::Force(i));
        } else {
            let p = self.physics.chassis_position();
            self.script.send(Message::doubles(
                0,
                TERRAIN_NODE_RANK,
                tag,
                &[p.x, p.y, p.z],
            ));
        }
    }
}

// ---------------------------------------------------------------------------

/// The multibody model behind a [TrackedMbsNode]: the virtual methods of
/// `ChVehicleCosimTrackedMBSNode`. Shoes are numbered track by track.
pub trait TrackedMbs {
    /// `InitializeMBS`. Returns the number of shoes of each track.
    fn initialize_mbs(
        &mut self,
        terrain_size: [f64; 2],
        terrain_height: f64,
        path: &[Vec3],
    ) -> Result<Vec<usize>, CosimError>;
    fn shoe_state(&self, track: usize, shoe: usize) -> BodyState;
    fn shoe_position(&self, track: usize, shoe: usize) -> Vec3;
    fn apply_shoe_force(&mut self, track: usize, shoe: usize, force: &TerrainForce);
    /// `GetTrackShoeContactGeometry`.
    fn shoe_geometry(&self) -> CosimGeometry;
    /// `GetTrackShoeMass`, in kg.
    fn shoe_mass(&self) -> f64;
    /// `GetSprocketAddendumRadius`, in m, the radius of an attached DBP rig.
    fn sprocket_addendum_radius(&self) -> f64;
    fn chassis_position(&self) -> Vec3;
    fn advance(&mut self, h: f64) -> Result<(), CosimError>;
    fn dbp_inputs(&self) -> (f64, f64) {
        (0., 0.)
    }
    /// `OnInitializeDBPRig`, with the motor function of the attached rig.
    fn on_initialize_dbp_rig(&mut self, _motor: RampToConstant) -> Result<(), CosimError> {
        Ok(())
    }
}

#[derive(Clone, Debug)]
enum TrackedKey {
    Census,
    Dims,
    PathCount,
    Path,
    Forces,
}

/// `ChVehicleCosimTrackedMBSNode` on rank 0. Its interface is always BODY.
pub struct TrackedMbsNode<P: TrackedMbs> {
    pub physics: P,
    pub step_size: f64,
    pub dbp: Option<DbpRig>,
    census: Option<Census>,
    dims: [f64; 3],
    path: Vec<Vec3>,
    tracks: Vec<usize>,
    step: i32,
    script: Script<TrackedKey>,
}

impl<P: TrackedMbs> TrackedMbsNode<P> {
    pub fn new(physics: P, step_size: f64) -> Option<Self> {
        check_step(step_size).ok()?;
        Some(Self {
            physics,
            step_size,
            dbp: None,
            census: None,
            dims: [0.; 3],
            path: Vec::new(),
            tracks: Vec::new(),
            step: 0,
            script: Script::default(),
        })
    }

    fn shoes(&self) -> impl Iterator<Item = (usize, usize)> + '_ {
        self.tracks
            .iter()
            .enumerate()
            .flat_map(|(i, &n)| (0..n).map(move |j| (i, j)))
    }

    fn after_path(&mut self) -> Result<(), CosimError> {
        let [h, x, y] = self.dims;
        self.tracks = self.physics.initialize_mbs([x, y], h, &self.path)?;
        let n = track_shoe_count(&self.tracks)?;
        let t = TERRAIN_NODE_RANK;
        self.script.send(Message::ints(0, t, 0, &[n]));
        let locations: Vec<Vec3> = self
            .shoes()
            .map(|(i, j)| self.physics.shoe_state(i, j).pos)
            .collect();
        self.script
            .send(Message::doubles(0, t, 0, &flat(&locations)));
        self.script.send(Message::chars(0, t, 0, &[0]));
        for m in self.physics.shoe_geometry().encode(0, t)? {
            self.script.send(m);
        }
        self.script
            .send(Message::doubles(0, t, 0, &[self.physics.shoe_mass()]));
        if let Some(rig) = &mut self.dbp {
            rig.initialize(self.physics.sprocket_addendum_radius(), self.step_size)?;
            let motor = rig.motor_function();
            self.physics.on_initialize_dbp_rig(motor)?;
        }
        Ok(())
    }
}

impl<P: TrackedMbs> Participant for TrackedMbsNode<P> {
    fn rank(&self) -> Rank {
        MBS_NODE_RANK
    }

    fn node_type(&self) -> NodeType {
        NodeType::MbsTracked
    }

    fn initialize(&mut self) -> Result<(), CosimError> {
        if !self.script.idle() || self.census.is_some() {
            return Err(CosimError::Phase("already initialized"));
        }
        self.script
            .gather(NodeType::MbsTracked.code(), TrackedKey::Census);
        Ok(())
    }

    fn synchronize(&mut self, step: i32, _time: f64) -> Result<(), CosimError> {
        if !self.script.idle() || self.census.is_none() {
            return Err(CosimError::Phase(
                "synchronize needs an initialized idle node",
            ));
        }
        self.step = step;
        let states: Vec<f64> = self
            .shoes()
            .flat_map(|(i, j)| self.physics.shoe_state(i, j).to_array())
            .collect();
        let n = states.len() / 13;
        self.script
            .send(Message::doubles(0, TERRAIN_NODE_RANK, step, &states));
        let want = Want::new(TERRAIN_NODE_RANK, step, Datatype::Double, 6 * n);
        self.script.recv(want, TrackedKey::Forces);
        Ok(())
    }

    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        check_step(step_size)?;
        if !self.script.idle() {
            return Err(CosimError::Phase("advance during an exchange"));
        }
        for h in substeps(step_size, self.step_size)? {
            self.physics.advance(h)?;
            if let Some(rig) = &mut self.dbp {
                let (v, dbp) = self.physics.dbp_inputs();
                rig.advance(v, dbp);
            }
        }
        Ok(())
    }

    fn poll(&mut self) -> Option<Op> {
        self.script.poll()
    }

    fn deliver(&mut self, input: Input) -> Result<(), CosimError> {
        let key = self.script.take(&input)?;
        let result = self.handle(key, input);
        self.script.guard(result)
    }
}

impl<P: TrackedMbs> TrackedMbsNode<P> {
    fn handle(&mut self, key: TrackedKey, input: Input) -> Result<(), CosimError> {
        let m = match input {
            Input::Message(m) => m,
            Input::Gathered(types) => {
                let census = Census::new(&types)?;
                // The census already refuses tires with a tracked MBS node.
                self.census = Some(census);
                let want = Want::new(TERRAIN_NODE_RANK, 0, Datatype::Double, 3);
                self.script.recv(want, TrackedKey::Dims);
                return Ok(());
            }
        };
        let t = TERRAIN_NODE_RANK;
        match key {
            TrackedKey::Census => {}
            TrackedKey::Dims => {
                let d = doubles(&m);
                self.dims = [d[0], d[1], d[2]];
                self.script
                    .recv(Want::new(t, 0, Datatype::Int, 1), TrackedKey::PathCount);
            }
            TrackedKey::PathCount => {
                let n = list_count(&m)?;
                if n > 0 {
                    self.script
                        .recv(Want::new(t, 0, Datatype::Double, 3 * n), TrackedKey::Path);
                } else {
                    self.after_path()?;
                }
            }
            TrackedKey::Path => {
                self.path = vec3s(&doubles(&m));
                self.after_path()?;
            }
            TrackedKey::Forces => {
                let d = doubles(&m);
                let shoes: Vec<_> = self.shoes().collect();
                for (k, (i, j)) in shoes.into_iter().enumerate() {
                    let mut f = TerrainForce::from_slice(&d[6 * k..]).unwrap_or_default();
                    f.point = self.physics.shoe_position(i, j);
                    self.physics.apply_shoe_force(i, j, &f);
                }
                let p = self.physics.chassis_position();
                let tag = self.step;
                self.script
                    .send(Message::doubles(0, t, tag, &[p.x, p.y, p.z]));
            }
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------

/// The tire model behind a [TireNode]: the virtual methods of
/// `ChVehicleCosimTireNode` (rigid, flexible and bypass tires).
pub trait Tire {
    fn interface(&self) -> InterfaceType;
    /// `InitializeTire` at the spindle location sent by the MBS node.
    fn initialize_tire(&mut self, location: Vec3) -> Result<(), CosimError>;
    /// Mass (kg), radius and width (m).
    fn mass(&self) -> f64;
    fn radius(&self) -> f64;
    fn width(&self) -> f64;
    /// The contact geometry sent to the terrain.
    fn geometry(&self) -> CosimGeometry;
    /// The spindle mass received from the MBS node, in kg (`SetMass`).
    fn set_spindle_mass(&mut self, _mass: f64) -> Result<(), CosimError> {
        Ok(())
    }
    fn apply_spindle_state(&mut self, state: &BodyState) -> Result<(), CosimError>;
    /// BODY interface: the terrain force on the tire.
    fn apply_spindle_force(&mut self, _force: &TerrainForce) {}
    /// MESH interface.
    fn load_mesh_state(&self) -> MeshState {
        MeshState::default()
    }
    fn apply_mesh_forces(&mut self, _contact: &MeshContact) -> Result<(), CosimError> {
        Ok(())
    }
    fn load_spindle_force(&self) -> TerrainForce {
        TerrainForce::default()
    }
    fn advance(&mut self, step_size: f64) -> Result<(), CosimError>;
}

/// `ChVehicleCosimTireNodeBypass`: a massless conduit with a cylinder that
/// tells the terrain the tire radius and width. Interface BODY.
#[derive(Clone, Debug)]
pub struct BypassTire {
    pub mass: f64,
    pub radius: f64,
    pub width: f64,
    pub force: TerrainForce,
}

impl BypassTire {
    pub fn new(mass: f64, radius: f64, width: f64) -> Option<Self> {
        (mass.is_finite() && radius.is_finite() && width.is_finite()).then_some(Self {
            mass,
            radius,
            width,
            force: TerrainForce::default(),
        })
    }
}

impl Tire for BypassTire {
    fn interface(&self) -> InterfaceType {
        InterfaceType::Body
    }
    fn initialize_tire(&mut self, _location: Vec3) -> Result<(), CosimError> {
        Ok(())
    }
    fn mass(&self) -> f64 {
        self.mass
    }
    fn radius(&self) -> f64 {
        self.radius
    }
    fn width(&self) -> f64 {
        self.width
    }
    fn geometry(&self) -> CosimGeometry {
        use crate::mbs_yaml::utils::{ContactMaterial, CylinderShape};
        // CylinderShape(VNULL, VECT_Y, radius, width, 0): SetFromAxisX, then
        // GetQuaternion with Chrono's branches (the trace is -1 here), times
        // QuatFromAngleY(pi/2).
        let [x, y, z] = crate::basis::Basis3::from_axis_x(Vec3::Y, None)
            .map(crate::basis::Basis3::axes)
            .unwrap_or([Vec3::X, Vec3::Y, Vec3::Z]);
        let rot = crate::mbd_matrix::Matrix33::from_columns(x, y, z)
            .quaternion()
            .unwrap_or(crate::math::Quat::IDENTITY)
            * crate::math::Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
        CosimGeometry {
            materials: vec![ContactMaterial::default()],
            cylinders: vec![CylinderShape {
                pos: Vec3::ZERO,
                rot,
                radius: self.radius,
                length: self.width,
                material: 0,
                color: None,
            }],
            ..CosimGeometry::default()
        }
    }
    fn apply_spindle_state(&mut self, _state: &BodyState) -> Result<(), CosimError> {
        Ok(())
    }
    fn apply_spindle_force(&mut self, force: &TerrainForce) {
        self.force = *force;
    }
    fn advance(&mut self, _step_size: f64) -> Result<(), CosimError> {
        Ok(())
    }
}

#[derive(Clone, Debug)]
enum TireKey {
    Census,
    Location,
    Load,
    State,
    Force,
    Indices,
    Forces(Vec<i32>),
}

/// `ChVehicleCosimTireNode` on rank 2 + index.
pub struct TireNode<P: Tire> {
    pub physics: P,
    pub index: u32,
    census: Option<Census>,
    location: Vec3,
    load: f64,
    step: i32,
    script: Script<TireKey>,
}

impl<P: Tire> TireNode<P> {
    pub fn new(physics: P, index: u32) -> Option<Self> {
        (index <= i32::MAX as u32 - 2).then_some(Self {
            physics,
            index,
            census: None,
            location: Vec3::ZERO,
            load: 0.,
            step: 0,
            script: Script::default(),
        })
    }

    /// Spindle location received at initialization.
    pub fn location(&self) -> Vec3 {
        self.location
    }

    /// Spindle mass received from the MBS node, in kg.
    pub fn spindle_load(&self) -> f64 {
        self.load
    }

    fn me(&self) -> Rank {
        tire_node_rank(self.index)
    }
}

impl<P: Tire> Participant for TireNode<P> {
    fn rank(&self) -> Rank {
        self.me()
    }

    fn node_type(&self) -> NodeType {
        NodeType::Tire
    }

    fn initialize(&mut self) -> Result<(), CosimError> {
        if !self.script.idle() || self.census.is_some() {
            return Err(CosimError::Phase("already initialized"));
        }
        self.script.gather(NodeType::Tire.code(), TireKey::Census);
        Ok(())
    }

    fn synchronize(&mut self, step: i32, _time: f64) -> Result<(), CosimError> {
        if !self.script.idle() || self.census.is_none() {
            return Err(CosimError::Phase(
                "synchronize needs an initialized idle node",
            ));
        }
        self.step = step;
        let want = Want::new(MBS_NODE_RANK, step, Datatype::Double, 13);
        self.script.recv(want, TireKey::State);
        Ok(())
    }

    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        check_step(step_size)?;
        if !self.script.idle() {
            return Err(CosimError::Phase("advance during an exchange"));
        }
        self.physics.advance(step_size)
    }

    fn poll(&mut self) -> Option<Op> {
        self.script.poll()
    }

    fn deliver(&mut self, input: Input) -> Result<(), CosimError> {
        let key = self.script.take(&input)?;
        let result = self.handle(key, input);
        self.script.guard(result)
    }
}

impl<P: Tire> TireNode<P> {
    fn handle(&mut self, key: TireKey, input: Input) -> Result<(), CosimError> {
        let (me, tag) = (self.me(), self.step);
        let (mbs, terrain) = (MBS_NODE_RANK, TERRAIN_NODE_RANK);
        let m = match input {
            Input::Message(m) => m,
            Input::Gathered(types) => {
                self.census = Some(Census::new(&types)?);
                self.script
                    .recv(Want::new(mbs, 0, Datatype::Double, 3), TireKey::Location);
                return Ok(());
            }
        };
        match key {
            TireKey::Census => {}
            TireKey::Location => {
                let d = doubles(&m);
                self.location = Vec3::new(d[0], d[1], d[2]);
                self.physics.initialize_tire(self.location)?;
                let p = &self.physics;
                let info = [p.mass(), p.radius(), p.width()];
                self.script.send(Message::doubles(me, mbs, 0, &info));
                self.script
                    .recv(Want::new(mbs, 0, Datatype::Double, 1), TireKey::Load);
            }
            TireKey::Load => {
                self.load = doubles(&m)[0];
                self.physics.set_spindle_mass(self.load)?;
                if self.index == 0 {
                    let c = u8::from(self.physics.interface() == InterfaceType::Mesh);
                    self.script.send(Message::chars(me, terrain, 0, &[c]));
                }
                for g in self.physics.geometry().encode(me, terrain)? {
                    self.script.send(g);
                }
                let load = self.load + self.physics.mass();
                self.script.send(Message::doubles(me, terrain, 0, &[load]));
            }
            TireKey::State => {
                let d = doubles(&m);
                let state = BodyState::from_slice(&d).unwrap_or_default();
                self.physics.apply_spindle_state(&state)?;
                match self.physics.interface() {
                    InterfaceType::Body => {
                        // A conduit: the received bytes go on unchanged.
                        self.script.send(Message {
                            source: me,
                            dest: terrain,
                            ..m
                        });
                        let want = Want::new(terrain, tag, Datatype::Double, 6);
                        self.script.recv(want, TireKey::Force);
                    }
                    InterfaceType::Mesh => {
                        let s = self.physics.load_mesh_state();
                        if s.vvel.len() != s.vpos.len() {
                            return Err(CosimError::Invalid(
                                "mesh state needs one velocity per vertex",
                            ));
                        }
                        let mut data = flat(&s.vpos);
                        data.extend(flat(&s.vvel));
                        self.script.send(Message::doubles(me, terrain, tag, &data));
                        let want = Want {
                            source: terrain,
                            tag,
                            datatype: Datatype::Int,
                            count: Count::Probe,
                        };
                        self.script.recv(want, TireKey::Indices);
                    }
                }
            }
            TireKey::Force => {
                let force = TerrainForce::from_slice(&doubles(&m)).unwrap_or_default();
                self.physics.apply_spindle_force(&force);
                self.script.send(Message {
                    source: me,
                    dest: mbs,
                    ..m
                });
            }
            TireKey::Indices => {
                let idx = m.as_ints().unwrap_or_default();
                let want = Want::new(terrain, tag, Datatype::Double, 3 * idx.len());
                self.script.recv(want, TireKey::Forces(idx));
            }
            TireKey::Forces(vidx) => {
                let contact = MeshContact {
                    vidx,
                    vforce: vec3s(&doubles(&m)),
                };
                self.physics.apply_mesh_forces(&contact)?;
                let f = self.physics.load_spindle_force().to_array();
                self.script.send(Message::doubles(me, mbs, tag, &f));
            }
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------

/// What the main terrain node learned at initialization.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TerrainSetup {
    pub wheeled: bool,
    pub interface: Option<InterfaceType>,
    /// Initial locations of the interacting objects (spindles or shoes).
    pub locations: Vec<Vec3>,
    /// One geometry per tire, or one shared by all track shoes.
    pub geometry: Vec<CosimGeometry>,
    /// `m_obj_map`: geometry index of each object.
    pub object_map: Vec<usize>,
    /// Load mass on each tire, or the mass of one track shoe, in kg.
    pub load_mass: Vec<f64>,
}

/// The terrain model behind a [TerrainNode]: the virtual methods of
/// `ChVehicleCosimTerrainNode` (rigid, SCM, granular OMP/DEM/SPH, CRM).
pub trait Terrain {
    /// `GetInitHeight`, in m.
    fn init_height(&self) -> f64;
    fn supports_mesh(&self) -> bool;
    /// `OnInitialize(num_objects)`, after the exchange.
    fn on_initialize(&mut self, setup: &TerrainSetup) -> Result<(), CosimError>;
    fn update_rigid_proxy(&mut self, i: usize, state: &BodyState);
    fn rigid_force(&mut self, i: usize) -> TerrainForce;
    fn update_mesh_proxy(&mut self, _i: usize, _state: &MeshState) {}
    fn mesh_force(&mut self, _i: usize) -> MeshContact {
        MeshContact::default()
    }
    /// `OnSynchronize`, with the chassis location received last.
    fn on_synchronize(&mut self, _step: i32, _time: f64, _chassis: Vec3) {}
    /// `OnAdvance`.
    fn advance(&mut self, step_size: f64) -> Result<(), CosimError>;
}

#[derive(Clone, Debug)]
enum TerrainKey {
    Census,
    ObjectCount,
    Locations,
    Interface,
    Geometry(usize),
    LoadMass(usize),
    State(usize),
    MeshState(usize),
    TrackStates,
    Chassis,
}

/// The path that the rigid and SCM terrain nodes give the MBS node: three
/// points along X at 0, length/2 and length, with the patch length of the
/// constructor or the specification file. A later `SetDimensions` does not
/// move it.
pub fn straight_path(length: f64) -> Vec<Vec3> {
    vec![
        Vec3::ZERO,
        Vec3::new(length / 2., 0., 0.),
        Vec3::new(length, 0., 0.),
    ]
}

/// `ChVehicleCosimTerrainNode` on the main terrain rank 1.
pub struct TerrainNode<P: Terrain> {
    pub physics: P,
    /// Patch length and width (`m_dimX`, `m_dimY`), in m.
    pub dims: [f64; 2],
    /// Bezier path points sent to the MBS node.
    pub path: Vec<Vec3>,
    census: Option<Census>,
    setup: TerrainSetup,
    objects: usize,
    reader: Option<GeometryReader>,
    rigid_contact: Vec<TerrainForce>,
    mesh_vertices: Vec<usize>,
    chassis: Vec3,
    step: i32,
    time: f64,
    script: Script<TerrainKey>,
}

impl<P: Terrain> TerrainNode<P> {
    pub fn new(physics: P, length: f64, width: f64) -> Option<Self> {
        (length.is_finite() && width.is_finite()).then_some(Self {
            physics,
            dims: [length, width],
            path: Vec::new(),
            census: None,
            setup: TerrainSetup::default(),
            objects: 0,
            reader: None,
            rigid_contact: Vec::new(),
            mesh_vertices: Vec::new(),
            chassis: Vec3::ZERO,
            step: 0,
            time: 0.,
            script: Script::default(),
        })
    }

    pub fn setup(&self) -> &TerrainSetup {
        &self.setup
    }

    /// Chassis location received at the last synchronization.
    pub fn chassis(&self) -> Vec3 {
        self.chassis
    }

    fn geometry_source(&self, i: usize) -> Rank {
        if self.setup.wheeled {
            tire_node_rank(i as u32)
        } else {
            MBS_NODE_RANK
        }
    }

    fn next_geometry(&mut self, i: usize) {
        let reader = GeometryReader::new(self.geometry_source(i));
        if let Some(want) = reader.want() {
            self.script.recv(want, TerrainKey::Geometry(i));
        }
        self.reader = Some(reader);
    }

    fn sync_wheeled(&mut self, i: usize) {
        let tag = self.step;
        if i >= self.objects {
            self.recv_chassis();
            return;
        }
        let src = tire_node_rank(i as u32);
        match self.setup.interface {
            Some(InterfaceType::Mesh) => {
                let n = 6 * self.mesh_vertices[self.setup.object_map[i]];
                self.script.recv(
                    Want::new(src, tag, Datatype::Double, n),
                    TerrainKey::MeshState(i),
                );
            }
            _ => self.script.recv(
                Want::new(src, tag, Datatype::Double, 13),
                TerrainKey::State(i),
            ),
        }
    }

    fn recv_chassis(&mut self) {
        let want = Want::new(MBS_NODE_RANK, self.step, Datatype::Double, 3);
        self.script.recv(want, TerrainKey::Chassis);
    }
}

impl<P: Terrain> Participant for TerrainNode<P> {
    fn rank(&self) -> Rank {
        TERRAIN_NODE_RANK
    }

    fn node_type(&self) -> NodeType {
        NodeType::Terrain
    }

    fn initialize(&mut self) -> Result<(), CosimError> {
        if !self.script.idle() || self.census.is_some() {
            return Err(CosimError::Phase("already initialized"));
        }
        self.script
            .gather(NodeType::Terrain.code(), TerrainKey::Census);
        Ok(())
    }

    fn synchronize(&mut self, step: i32, time: f64) -> Result<(), CosimError> {
        if !self.script.idle() || self.census.is_none() {
            return Err(CosimError::Phase(
                "synchronize needs an initialized idle node",
            ));
        }
        self.step = step;
        self.time = time;
        match (self.setup.wheeled, self.setup.interface) {
            (true, _) => self.sync_wheeled(0),
            (false, Some(InterfaceType::Body)) => {
                let want = Want::new(MBS_NODE_RANK, step, Datatype::Double, 13 * self.objects);
                self.script.recv(want, TerrainKey::TrackStates);
            }
            // Chrono leaves SynchronizeTrackedMesh empty.
            (false, _) => self.recv_chassis(),
        }
        Ok(())
    }

    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        check_step(step_size)?;
        if !self.script.idle() {
            return Err(CosimError::Phase("advance during an exchange"));
        }
        self.physics.advance(step_size)
    }

    fn poll(&mut self) -> Option<Op> {
        self.script.poll()
    }

    fn deliver(&mut self, input: Input) -> Result<(), CosimError> {
        let key = self.script.take(&input)?;
        let result = self.handle(key, input);
        self.script.guard(result)
    }
}

impl<P: Terrain> TerrainNode<P> {
    fn handle(&mut self, key: TerrainKey, input: Input) -> Result<(), CosimError> {
        let (me, mbs, tag) = (TERRAIN_NODE_RANK, MBS_NODE_RANK, self.step);
        let m = match input {
            Input::Message(m) => m,
            Input::Gathered(types) => {
                let census = Census::new(&types)?;
                self.setup.wheeled = census.wheeled_mbs == 1;
                self.census = Some(census);
                // The proxy bodies are 0.05 m thick.
                let [x, y] = self.dims;
                let dims = [self.physics.init_height() + 0.05, x, y];
                self.script.send(Message::doubles(me, mbs, 0, &dims));
                let n = int(self.path.len())?;
                self.script.send(Message::ints(me, mbs, 0, &[n]));
                if n > 0 {
                    self.script
                        .send(Message::doubles(me, mbs, 0, &flat(&self.path)));
                }
                self.script
                    .recv(Want::new(mbs, 0, Datatype::Int, 1), TerrainKey::ObjectCount);
                return Ok(());
            }
        };
        match key {
            TerrainKey::Census => {}
            TerrainKey::ObjectCount => {
                self.objects = list_count(&m)?;
                if self.objects == 0 {
                    return Err(CosimError::Invalid("empty object list"));
                }
                let want = Want::new(mbs, 0, Datatype::Double, 3 * self.objects);
                self.script.recv(want, TerrainKey::Locations);
            }
            TerrainKey::Locations => {
                self.setup.locations = vec3s(&doubles(&m));
                let src = if self.setup.wheeled {
                    tire_node_rank(0)
                } else {
                    mbs
                };
                self.script
                    .recv(Want::new(src, 0, Datatype::Char, 1), TerrainKey::Interface);
            }
            TerrainKey::Interface => {
                let mesh = m.bytes[0] != 0;
                if mesh && !self.physics.supports_mesh() {
                    return Err(CosimError::Invalid(
                        "terrain does not support the MESH interface",
                    ));
                }
                self.setup.interface = Some(if mesh {
                    InterfaceType::Mesh
                } else {
                    InterfaceType::Body
                });
                self.rigid_contact = vec![TerrainForce::default(); self.objects];
                let shapes = if self.setup.wheeled { self.objects } else { 1 };
                self.setup.object_map = if self.setup.wheeled {
                    (0..self.objects).collect()
                } else {
                    vec![0; self.objects]
                };
                if shapes == 0 {
                    return self.physics.on_initialize(&self.setup);
                }
                self.next_geometry(0);
            }
            TerrainKey::Geometry(i) => {
                let mut reader = self.reader.take().ok_or(CosimError::Phase("no geometry"))?;
                if let Err(e) = reader.accept(&m) {
                    self.reader = Some(reader);
                    return Err(e);
                }
                if let Some(want) = reader.want() {
                    self.script.recv(want, TerrainKey::Geometry(i));
                    self.reader = Some(reader);
                    return Ok(());
                }
                let g = reader.finish().unwrap_or_default();
                let mesh = self.setup.interface == Some(InterfaceType::Mesh);
                if mesh && g.meshes.len() != 1 {
                    return Err(CosimError::Invalid("MESH interface needs exactly one mesh"));
                }
                self.mesh_vertices
                    .push(g.meshes.first().map_or(0, |m| m.vertices.len()));
                self.setup.geometry.push(g);
                let want = Want::new(self.geometry_source(i), 0, Datatype::Double, 1);
                self.script.recv(want, TerrainKey::LoadMass(i));
            }
            TerrainKey::LoadMass(i) => {
                self.setup.load_mass.push(doubles(&m)[0]);
                if self.setup.wheeled && i + 1 < self.objects {
                    self.next_geometry(i + 1);
                } else {
                    self.physics.on_initialize(&self.setup)?;
                }
            }
            TerrainKey::State(i) => {
                let state = BodyState::from_slice(&doubles(&m)).unwrap_or_default();
                self.physics.update_rigid_proxy(i, &state);
                if tag > 0 {
                    self.rigid_contact[i] = self.physics.rigid_force(i);
                }
                let f = self.rigid_contact[i].to_array();
                self.script.send(Message::doubles(me, m.source, tag, &f));
                self.sync_wheeled(i + 1);
            }
            TerrainKey::MeshState(i) => {
                let d = doubles(&m);
                let nv = d.len() / 6;
                let state = MeshState {
                    vpos: vec3s(&d[..3 * nv]),
                    vvel: vec3s(&d[3 * nv..]),
                };
                self.physics.update_mesh_proxy(i, &state);
                let contact = if tag == 0 {
                    MeshContact::default()
                } else {
                    self.physics.mesh_force(i)
                };
                if contact.vforce.len() != contact.vidx.len() {
                    return Err(CosimError::Invalid(
                        "mesh contact needs one force per index",
                    ));
                }
                self.script
                    .send(Message::ints(me, m.source, tag, &contact.vidx));
                self.script
                    .send(Message::doubles(me, m.source, tag, &flat(&contact.vforce)));
                self.sync_wheeled(i + 1);
            }
            TerrainKey::TrackStates => {
                let d = doubles(&m);
                let mut forces = Vec::with_capacity(6 * self.objects);
                for i in 0..self.objects {
                    let state = BodyState::from_slice(&d[13 * i..]).unwrap_or_default();
                    self.physics.update_rigid_proxy(i, &state);
                    if tag > 0 {
                        self.rigid_contact[i] = self.physics.rigid_force(i);
                    }
                    forces.extend(self.rigid_contact[i].to_array());
                }
                self.script.send(Message::doubles(me, mbs, tag, &forces));
                self.recv_chassis();
            }
            TerrainKey::Chassis => {
                let d = doubles(&m);
                self.chassis = Vec3::new(d[0], d[1], d[2]);
                self.physics.on_synchronize(tag, self.time, self.chassis);
            }
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------

/// `ChVehicleCosimOtherNode`: a terrain rank that only takes part in the
/// all-gather, for terrain models that run on several ranks.
pub struct OtherNode {
    rank: Rank,
    census: Option<Census>,
    script: Script<()>,
}

impl OtherNode {
    /// Ranks 0 and 1 belong to the MBS and the main terrain node.
    pub fn new(rank: Rank) -> Option<Self> {
        (rank > TERRAIN_NODE_RANK).then_some(Self {
            rank,
            census: None,
            script: Script::default(),
        })
    }

    pub fn census(&self) -> Option<&Census> {
        self.census.as_ref()
    }

    // The steps do nothing, but not during the census or after an abort.
    fn ready(&self) -> Result<(), CosimError> {
        if self.script.idle() && self.census.is_some() {
            Ok(())
        } else {
            Err(CosimError::Phase("the other node is not initialized"))
        }
    }
}

impl Participant for OtherNode {
    fn rank(&self) -> Rank {
        self.rank
    }
    fn node_type(&self) -> NodeType {
        NodeType::Terrain
    }
    fn initialize(&mut self) -> Result<(), CosimError> {
        if !self.script.idle() || self.census.is_some() {
            return Err(CosimError::Phase("already initialized"));
        }
        self.script.gather(NodeType::Terrain.code(), ());
        Ok(())
    }
    fn synchronize(&mut self, _step: i32, _time: f64) -> Result<(), CosimError> {
        self.ready()
    }
    fn advance(&mut self, _step_size: f64) -> Result<(), CosimError> {
        self.ready()
    }
    fn poll(&mut self) -> Option<Op> {
        self.script.poll()
    }
    fn deliver(&mut self, input: Input) -> Result<(), CosimError> {
        self.script.take(&input)?;
        let result = match input {
            Input::Gathered(types) => Census::new(&types).map(|c| self.census = Some(c)),
            Input::Message(_) => Ok(()),
        };
        self.script.guard(result)
    }
}
