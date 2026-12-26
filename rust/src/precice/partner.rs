//! An in-memory coupling partner and the recording participant of
//! `src/tests/rust/precice-adapter.sh`.
use super::{Adapter, Block, Error, MeshType, OutputDb, Participant, ReadTime, Solver};
use crate::chrono_io::output::Channel;
use crate::math::Vec3;
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

/// Event rows shared by a partner and a probe: event code, then numbers.
pub type Trace = Rc<RefCell<Vec<Vec<f64>>>>;

/// Most rows one trace keeps; later events are dropped.
const MAX_ROWS: usize = 100_000;

pub(super) fn record(trace: &Trace, row: Vec<f64>) {
    let mut rows = trace.borrow_mut();
    if rows.len() < MAX_ROWS {
        rows.push(row);
    }
}

/// Names of the reference generators as numbers; other names are 0.
fn code(name: &str) -> f64 {
    let codes = [
        ("SolidMesh", 1.),
        ("SolidPlane", 2.),
        ("SolidAddedMass1", 3.),
        ("SolidAddedMass2", 4.),
        ("FluidAddedMass", 5.),
        ("FluidMesh", 6.),
        ("Force", 1.),
        ("Displacement", 2.),
        ("Pressure", 3.),
        ("Flux", 4.),
        ("am1", 5.),
        ("am2", 6.),
        ("BodyRefs", 7.),
        ("BodyPoints", 8.),
        ("PlaneRefs", 9.),
        ("PlanePoints", 10.),
        ("Torque", 7.),
        ("Position", 8.),
        ("Rotation", 9.),
        ("Velocity", 10.),
        ("AngularVelocity", 11.),
        ("Acceleration", 12.),
        ("AngularAcceleration", 13.),
        ("Force2D", 14.),
        ("Torque2D", 15.),
        ("Position2D", 16.),
        ("Rotation2D", 17.),
        ("Displacement2D", 18.),
        ("Velocity2D", 19.),
        ("AngularVelocity2D", 20.),
        ("Acceleration2D", 21.),
        ("AngularAcceleration2D", 22.),
    ];
    codes
        .iter()
        .find(|(n, _)| *n == name)
        .map_or(0., |(_, c)| *c)
}

/// Coupling schedule of [ScriptedPartner]. Times in seconds.
#[derive(Debug, Clone, PartialEq)]
pub struct Script {
    pub window: f64,
    pub end: f64,
    /// Passes per window; more than one asks for checkpoints.
    pub iterations: usize,
    pub initial_data: bool,
    /// The partner asks for the edges of every mesh.
    pub connectivity: bool,
    /// Factor of the read values (1 by default).
    pub scale: f64,
    /// Mesh dimensions (default 3) and data dimensions (default 1).
    pub mesh_dimensions: BTreeMap<String, usize>,
    pub data_dimensions: BTreeMap<String, usize>,
}

impl Script {
    /// The schedule of the reference generators (src/tests/rust/precice-mock.hpp):
    /// SolidPlane, PlaneRefs and PlanePoints are 2D; Force, Displacement and
    /// the multibody vectors have three components, their 2D variants two.
    pub fn reference(window: f64, end: f64, iterations: usize, initial_data: bool) -> Self {
        let owned =
            |list: &[(&str, usize)]| list.iter().map(|(n, d)| (n.to_string(), *d)).collect();
        Self {
            window,
            end,
            iterations,
            initial_data,
            connectivity: false,
            scale: 1.,
            mesh_dimensions: owned(&[("SolidPlane", 2), ("PlaneRefs", 2), ("PlanePoints", 2)]),
            data_dimensions: owned(&[
                ("Force", 3),
                ("Displacement", 3),
                ("Torque", 3),
                ("Position", 3),
                ("Rotation", 3),
                ("Velocity", 3),
                ("AngularVelocity", 3),
                ("Acceleration", 3),
                ("AngularAcceleration", 3),
                ("Force2D", 2),
                ("Position2D", 2),
                ("Displacement2D", 2),
                ("Velocity2D", 2),
                ("Acceleration2D", 2),
            ]),
        }
    }
}

/// A deterministic coupling partner held in memory. Windows last
/// `window` seconds until `end`; each repeats `iterations` times with a
/// checkpoint request at its start and a rollback after every pass but the
/// last. The largest step is the rest of the window. A read value for
/// vertex `id`, component `c` is
/// `1000 w + 100 k + 10 id + c + 0.5 t + 0.01 mesh + 0.001 data` for window
/// `w`, pass `k`, time `t` within the window plus the relative read time,
/// and the codes of the reference names.
#[derive(Debug)]
pub struct ScriptedPartner {
    script: Script,
    trace: Trace,
    offset: f64,
    window: usize,
    pass: usize,
    write: bool,
    read: bool,
    complete: bool,
    ongoing: bool,
    next: BTreeMap<String, i32>,
}

impl ScriptedPartner {
    /// Reject windows and end times that are not finite and positive, and
    /// more than 1000 passes or 10^6 windows.
    pub fn new(script: Script, trace: Trace) -> Option<Self> {
        let windows = script.end / script.window;
        if !(script.window > 0. && script.end > 0. && windows <= 1e6)
            || !script.window.is_finite()
            || !script.scale.is_finite()
            || !(1..=1000).contains(&script.iterations)
            || script
                .mesh_dimensions
                .values()
                .chain(script.data_dimensions.values())
                .any(|d| !(1..=3).contains(d))
        {
            return None;
        }
        let write = script.iterations > 1;
        Some(Self {
            script,
            trace,
            offset: 0.,
            window: 0,
            pass: 0,
            write,
            read: false,
            complete: false,
            ongoing: true,
            next: BTreeMap::new(),
        })
    }
}

impl Participant for ScriptedPartner {
    fn mesh_dimensions(&self, mesh: &str) -> usize {
        *self.script.mesh_dimensions.get(mesh).unwrap_or(&3)
    }
    fn data_dimensions(&self, _mesh: &str, data: &str) -> usize {
        *self.script.data_dimensions.get(data).unwrap_or(&1)
    }
    fn set_mesh_vertices(&mut self, mesh: &str, positions: &[f64], ids: &mut [i32]) {
        let next = self.next.entry(mesh.to_owned()).or_default();
        for id in ids.iter_mut() {
            *id = *next;
            *next += 1;
        }
        let mut row = vec![15., code(mesh), ids.len() as f64];
        row.extend_from_slice(positions);
        record(&self.trace, row);
    }
    fn requires_mesh_connectivity(&self, _mesh: &str) -> bool {
        self.script.connectivity
    }
    fn set_mesh_edges(&mut self, mesh: &str, ids: &[i32]) {
        let mut row = vec![17., code(mesh)];
        row.extend(ids.iter().map(|&id| f64::from(id)));
        record(&self.trace, row);
    }
    fn requires_initial_data(&mut self) -> bool {
        self.script.initial_data
    }
    fn initialize(&mut self) {
        record(&self.trace, vec![11.]);
    }
    fn max_time_step_size(&self) -> f64 {
        self.script.window - self.offset
    }
    fn is_coupling_ongoing(&self) -> bool {
        self.ongoing
    }
    fn is_time_window_complete(&self) -> bool {
        self.complete
    }
    fn requires_writing_checkpoint(&mut self) -> bool {
        std::mem::take(&mut self.write)
    }
    fn requires_reading_checkpoint(&mut self) -> bool {
        std::mem::take(&mut self.read)
    }
    fn advance(&mut self, dt: f64) {
        record(&self.trace, vec![12., dt]);
        let s = &self.script;
        self.offset += dt;
        self.complete = false;
        if self.offset >= s.window - 1e-12 {
            self.offset = 0.;
            if self.pass + 1 < s.iterations {
                self.pass += 1;
                self.read = true;
            } else {
                self.pass = 0;
                self.window += 1;
                self.complete = true;
                self.write = s.iterations > 1;
                self.ongoing = self.window as f64 * s.window < s.end - 1e-12;
            }
        }
    }
    fn write_data(&mut self, mesh: &str, data: &str, ids: &[i32], values: &[f64]) {
        let mut row = vec![14., code(mesh), code(data), ids.len() as f64];
        row.extend_from_slice(values);
        record(&self.trace, row);
    }
    fn read_data(
        &mut self,
        mesh: &str,
        data: &str,
        ids: &[i32],
        relative_time: f64,
        values: &mut [f64],
    ) {
        let (m, d) = (code(mesh), code(data));
        let dim = values.len() / ids.len().max(1);
        for (i, id) in ids.iter().enumerate() {
            for c in 0..dim {
                let value = 1000.0 * self.window as f64
                    + 100.0 * self.pass as f64
                    + 10.0 * *id as f64
                    + c as f64
                    + 0.5 * (self.offset + relative_time)
                    + 0.01 * m
                    + 0.001 * d;
                values[i * dim + c] = self.script.scale * value;
            }
        }
        let mut row = vec![13., m, d, relative_time];
        row.extend_from_slice(values);
        record(&self.trace, row);
    }
    fn finalize(&mut self) {
        record(&self.trace, vec![16.]);
    }
}

/// Configuration of [Probe], as in the reference generator.
#[derive(Debug, Clone, PartialEq)]
pub struct ProbeOptions {
    pub participant: String,
    /// Configure the interfaces at all.
    pub interfaces: bool,
    pub gravity: bool,
    /// Largest solver step in seconds.
    pub step: f64,
    pub bodies: usize,
    pub window_end: bool,
}

impl Default for ProbeOptions {
    fn default() -> Self {
        Self {
            participant: "Solid".to_owned(),
            interfaces: true,
            gravity: true,
            step: 0.04,
            bodies: 0,
            window_end: false,
        }
    }
}

/// The recording participant: its state x advances by
/// dt (1 + 1e-4 F + 0.01 g_y), with F the sum of the last read blocks.
/// Events: 1 initialize, 2 read (x, block sums), 3 and 4 write and read
/// checkpoint (time, x), 5 advance (time, dt, x), 6 gravity query, 7 gravity
/// set, 8 finalize (x), 9 added mass received (weighted block sums).
#[derive(Debug)]
pub struct Probe {
    options: ProbeOptions,
    trace: Trace,
    x: f64,
    saved: f64,
    force: f64,
    gravity: Vec3,
}

impl Probe {
    pub fn new(options: ProbeOptions, trace: Trace) -> Self {
        Self {
            options,
            trace,
            x: 0.25,
            saved: 0.,
            force: 0.,
            gravity: Vec3::new(0., -9.81, 0.),
        }
    }

    /// The constructor of the C++ probe: participant name, read time and
    /// the interfaces of a Fluid or Solid participant.
    pub fn configure<P: Participant>(&self, adapter: &mut Adapter<P>) -> Result<(), Error> {
        let o = &self.options;
        adapter.set_participant_name(&o.participant)?;
        if o.window_end {
            adapter.set_read_time(ReadTime::WindowEnd)?;
        }
        if !o.interfaces {
            return Ok(());
        }
        if o.participant == "Fluid" {
            adapter.add_coupling_mesh_interface(
                "FluidMesh",
                MeshType::Generic,
                &["Force"],
                &["Displacement"],
            )
        } else {
            adapter.add_coupling_mesh_interface(
                "SolidMesh",
                MeshType::RigidBodyPoints,
                &["Displacement"],
                &["Force"],
            )?;
            adapter.add_coupling_mesh_interface(
                "SolidPlane",
                MeshType::FeaMeshNodes,
                &["Flux"],
                &["Pressure"],
            )
        }
    }

    pub fn state(&self) -> f64 {
        self.x
    }
}

impl<P: Participant> Solver<P> for Probe {
    fn initialize(&mut self, adapter: &mut Adapter<P>) -> Result<(), Error> {
        record(&self.trace, vec![1.]);
        if self.options.participant == "Fluid" {
            return adapter.register_mesh("FluidMesh", &[Vec3::ZERO, Vec3::Y]);
        }
        adapter.register_mesh("SolidMesh", &[Vec3::ZERO, Vec3::X, Vec3::new(0., 2., 0.5)])?;
        if adapter.mesh("SolidPlane").is_some() {
            adapter.register_mesh_flat("SolidPlane", &[0., 0., 0.5, 0.25])?;
        }
        Ok(())
    }
    fn on_read_data(&mut self, adapter: &Adapter<P>) {
        let mut row = vec![2., self.x];
        for mesh in adapter.mesh_names() {
            for data in adapter.read_names(mesh) {
                if adapter.data_used(mesh, data) == Some(true) {
                    let sum: f64 = adapter.data_block(mesh, data).unwrap_or(&[]).iter().sum();
                    row.push(sum);
                    self.force += sum;
                }
            }
        }
        record(&self.trace, row);
    }
    fn on_write_data(&mut self, adapter: &mut Adapter<P>) -> Result<(), Error> {
        let x = self.x;
        if self.options.participant == "Fluid" {
            return adapter.set_data_block("FluidMesh", "Force", &[x, 1., 2., x, -1., 0.5]);
        }
        let d: Vec<f64> = (0..3)
            .flat_map(|i| (0..3).map(move |c| x + i as f64 + 0.1 * c as f64))
            .collect();
        adapter.set_data_block("SolidMesh", "Displacement", &d)?;
        if adapter.data_block("SolidPlane", "Flux").is_some() {
            adapter.set_data_block("SolidPlane", "Flux", &[x, 2. * x])?;
        }
        Ok(())
    }
    fn on_read_checkpoint(&mut self, time: f64) -> Result<(), Error> {
        record(&self.trace, vec![4., time, self.x]);
        self.x = self.saved;
        Ok(())
    }
    fn on_write_checkpoint(&mut self, time: f64) -> Result<(), Error> {
        record(&self.trace, vec![3., time, self.x]);
        self.saved = self.x;
        Ok(())
    }
    fn time_step(&self, max: f64) -> f64 {
        max.min(self.options.step)
    }
    fn advance(&mut self, time: f64, dt: f64) -> Result<(), Error> {
        self.x += dt * (1. + 1e-4 * self.force + 0.01 * self.gravity.y);
        self.force = 0.;
        record(&self.trace, vec![5., time, dt, self.x]);
        Ok(())
    }
    fn finalize(&mut self) {
        record(&self.trace, vec![8., self.x]);
    }
    fn supports_gravity(&self) -> bool {
        self.options.gravity
    }
    fn gravity(&mut self) -> Vec3 {
        record(&self.trace, vec![6.]);
        Vec3::new(0., -9.81, 0.)
    }
    fn set_gravity(&mut self, gravity: Vec3) {
        self.gravity = gravity;
        record(&self.trace, vec![7., gravity.x, gravity.y, gravity.z]);
    }
    fn fsi_bodies(&self) -> usize {
        self.options.bodies
    }
    fn on_read_added_mass(&mut self, blocks: &[Block]) {
        let mut row = vec![9.];
        for block in blocks {
            let mut s = 0.;
            for (r, line) in block.iter().enumerate() {
                for (c, v) in line.iter().enumerate() {
                    s += (6 * r + c + 1) as f64 * v;
                }
            }
            row.push(s);
        }
        record(&self.trace, row);
    }
    fn on_write_added_mass(&mut self, blocks: &mut [Block]) {
        for (b, block) in blocks.iter_mut().enumerate() {
            for (r, line) in block.iter_mut().enumerate() {
                for (c, v) in line.iter_mut().enumerate() {
                    *v = b as f64 + 0.1 * r as f64 + 0.01 * c as f64 + self.x;
                }
            }
        }
    }
}

/// The participant of precice-output.sh: as [Probe] without gravity, its
/// state x advances by dt (1 + 1e-4 F); its OnWriteOutput records
/// (40, frame, time) and writes the channel "x" (units "m").
#[derive(Debug)]
pub struct OutputProbe {
    options: ProbeOptions,
    trace: Trace,
    x: f64,
    saved: f64,
    force: f64,
}

impl OutputProbe {
    pub fn new(options: ProbeOptions, trace: Trace) -> Self {
        Self {
            options,
            trace,
            x: 0.25,
            saved: 0.,
            force: 0.,
        }
    }

    /// The constructor of the C++ probe: participant name and, for a
    /// Fluid or Solid participant, its interfaces.
    pub fn configure<P: Participant>(&self, adapter: &mut Adapter<P>) -> Result<(), Error> {
        Probe::new(self.options.clone(), self.trace.clone()).configure(adapter)
    }

    pub fn state(&self) -> f64 {
        self.x
    }
}

impl<P: Participant> Solver<P> for OutputProbe {
    fn initialize(&mut self, adapter: &mut Adapter<P>) -> Result<(), Error> {
        if self.options.participant == "Fluid" {
            return adapter.register_mesh("FluidMesh", &[Vec3::ZERO, Vec3::Y]);
        }
        adapter.register_mesh("SolidMesh", &[Vec3::ZERO, Vec3::X, Vec3::new(0., 2., 0.5)])?;
        if adapter.mesh("SolidPlane").is_some() {
            adapter.register_mesh_flat("SolidPlane", &[0., 0., 0.5, 0.25])?;
        }
        Ok(())
    }
    fn on_read_data(&mut self, adapter: &Adapter<P>) {
        for mesh in adapter.mesh_names() {
            for data in adapter.read_names(mesh) {
                if adapter.data_used(mesh, data) == Some(true) {
                    self.force += adapter
                        .data_block(mesh, data)
                        .unwrap_or(&[])
                        .iter()
                        .sum::<f64>();
                }
            }
        }
    }
    fn on_write_data(&mut self, adapter: &mut Adapter<P>) -> Result<(), Error> {
        let mut probe = Probe::new(self.options.clone(), self.trace.clone());
        probe.x = self.x;
        Solver::<P>::on_write_data(&mut probe, adapter)
    }
    fn on_read_checkpoint(&mut self, _time: f64) -> Result<(), Error> {
        self.x = self.saved;
        Ok(())
    }
    fn on_write_checkpoint(&mut self, _time: f64) -> Result<(), Error> {
        self.saved = self.x;
        Ok(())
    }
    fn time_step(&self, max: f64) -> f64 {
        max.min(self.options.step)
    }
    fn advance(&mut self, _time: f64, dt: f64) -> Result<(), Error> {
        self.x += dt * (1. + 1e-4 * self.force);
        self.force = 0.;
        Ok(())
    }
    fn fsi_bodies(&self) -> usize {
        self.options.bodies
    }
    fn on_write_added_mass(&mut self, blocks: &mut [Block]) {
        for line in blocks.iter_mut().flat_map(|b| b.iter_mut()) {
            line.fill(self.x);
        }
    }
    fn on_write_output(&mut self, frame: usize, time: f64, db: &mut OutputDb) -> Result<(), Error> {
        record(&self.trace, vec![40., frame as f64, time]);
        let x = Channel {
            name: "x".to_owned(),
            units: "m".to_owned(),
            value: self.x,
        };
        let frame = i32::try_from(frame).map_err(|_| Error::Solver)?;
        db.write(frame, time, &[], &[x]).map_err(|_| Error::Solver)
    }
}
