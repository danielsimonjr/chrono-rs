//! Granular dynamics with `dem.wgsl`, the GPU form of [chrono_rs::dem].

use crate::{Error, Gpu, Kernel};
use chrono_rs::{
    dem::{
        device::{restore_history, Batch, Layout, Setup},
        Particle,
    },
    math::{Frame, Vec3},
};
use wgpu::{BindGroup, Buffer, BufferUsages, ComputePass, ComputePipeline};

pub use chrono_rs::dem::device::MAX_STEPS;

const SOURCE: &str = include_str!("../shaders/dem.wgsl");

/// A granular solver whose steps run on a GPU.
///
/// Configure a CPU [solver](chrono_rs::dem::Dem) and pass it to [Dem::new].
/// Its contact laws, integrators, boundaries, spins, shear history and pending
/// loads all continue on the GPU. [Dem::state] returns it after a run. Values
/// enter and leave in f64 and in the units of the CPU solver.
///
/// # Precision
///
/// Particles, free spheres and contacts use f32. Each input rounds to the
/// nearest f32. When the box does not contain the world origin, the device
/// stores positions relative to the centre of the box, as the C++ solver
/// stores integer positions inside a subdomain. A position thus has a
/// resolution of 6 × 10⁻⁸ times the largest coordinate in the box frame:
/// 2.4 × 10⁻⁷ m in a 4 m box at any distance from the origin. Keep contact
/// overlaps far above it; with an overlap of 10⁻⁴ of the box size, the contact
/// forces carry a relative error near 10⁻³. Fixed particles and spheres keep
/// their f64 inputs. Prescribed boundaries move in f64 and round to f32 once
/// per step. Time is an f64 sum.
///
/// Each step bins the grains in a hash grid with cells slightly wider than one diameter, so
/// the work grows linearly with the number of grains. A grain can touch at
/// most [MAX_PARTNERS](chrono_rs::dem::device::MAX_PARTNERS) others; a step
/// with more fails without a change.
#[derive(Debug)]
pub struct Dem {
    gpu: Gpu,
    state: chrono_rs::dem::Dem,
    layout: Layout,
    main: ComputePipeline,
    // [history copy][parity of the step]
    bindings: Vec<[BindGroup; 2]>,
    // countCells, scanCells and fillCells, each with [parity of the step].
    broadphase: [(ComputePipeline, [BindGroup; 2]); 3],
    spheres: Option<(ComputePipeline, BindGroup)>,
    states: [Buffer; 2],
    parameters: Buffer,
    walls: Buffer,
    histories: Vec<Buffer>,
    readback: Buffer,
    // The history copy that the next run overwrites. The other is committed.
    trial: usize,
    // Whether the shear history in the CPU solver is the committed one.
    complete: bool,
}

impl Dem {
    /// Every value must have a finite f32 approximation, and every positive
    /// value a normal one.
    pub fn new(gpu: &Gpu, state: chrono_rs::dem::Dem) -> Result<Self, Error> {
        let Setup {
            layout,
            triangles,
            history,
        } = Setup::new(&state)?;
        let limits = gpu.device().limits();
        let binding = (layout.state.max(layout.walls).max(layout.history)).max(layout.grid) as u64;
        if binding > limits.max_storage_buffer_binding_size
            || binding.max(layout.readback as u64) > limits.max_buffer_size
            || layout.groups > limits.max_compute_workgroups_per_dimension as usize
        {
            return Err(Error::TooLarge("DEM particle and boundary count"));
        }
        let kernel = |entry| {
            gpu.pipeline(Kernel {
                source: SOURCE,
                entry,
            })
        };
        let main = kernel("main")?;
        let storage = BufferUsages::STORAGE | BufferUsages::COPY_DST | BufferUsages::COPY_SRC;
        let buffer = |size: usize, usage| gpu.buffer(size as u64, usage);
        let states = [
            buffer(layout.state, storage)?,
            buffer(layout.state, storage)?,
        ];
        let uniform = BufferUsages::UNIFORM | BufferUsages::COPY_DST;
        let parameters = buffer(layout.parameters, uniform)?;
        // A new buffer is zero, which is the state that main leaves behind.
        let grid = buffer(layout.grid, storage)?;
        // scanCells takes only the number of grains from the state and does
        // not read the parameters.
        let cells = |entry| -> Result<_, Error> {
            let pipeline = kernel(entry)?;
            let bind = |state| {
                let buffers = [(0, state), (5, &grid), (2, &parameters)];
                let used = if entry == "scanCells" { 2 } else { 3 };
                gpu.bind(&pipeline, &buffers[..used])
            };
            let bindings = [bind(&states[0])?, bind(&states[1])?];
            Ok((pipeline, bindings))
        };
        let broadphase = [
            cells("countCells")?,
            cells("scanCells")?,
            cells("fillCells")?,
        ];
        let walls = buffer(layout.walls, storage)?;
        gpu.write(&walls, layout.triangles as u64, &triangles)?;
        let readback = buffer(
            layout.readback,
            BufferUsages::MAP_READ | BufferUsages::COPY_DST,
        )?;
        let mut histories = Vec::new();
        let mut bindings = Vec::new();
        for _ in 0..layout.histories {
            let copy = buffer(layout.history, storage)?;
            // Only the committed copy matters before the first run.
            gpu.write(&copy, 0, &history)?;
            let bind = |from: usize| {
                let (input, output) = (&states[from], &states[1 - from]);
                let buffers = [
                    (0, input),
                    (1, output),
                    (2, &parameters),
                    (3, &copy),
                    (4, &walls),
                    (5, &grid),
                ];
                gpu.bind(&main, &buffers)
            };
            bindings.push([bind(0)?, bind(1)?]);
            histories.push(copy);
        }
        let spheres = if layout.prefix > layout.spheres {
            let pipeline = kernel("updateSpheres")?;
            // The shader takes only the number of grains from the state.
            let buffers = [(0, &states[0]), (2, &parameters), (4, &walls)];
            let bindings = gpu.bind(&pipeline, &buffers)?;
            Some((pipeline, bindings))
        } else {
            None
        };
        Ok(Self {
            gpu: gpu.clone(),
            state,
            layout,
            main,
            bindings,
            broadphase,
            spheres,
            states,
            parameters,
            walls,
            histories,
            readback,
            trial: 0,
            complete: true,
        })
    }

    /// The CPU solver after the last successful run, ready for every query,
    /// for a checkpoint or to continue on the CPU. With multi-step friction,
    /// the first call after a run reads the shear history from the GPU.
    pub fn state(&mut self) -> Result<&chrono_rs::dem::Dem, Error> {
        if !self.complete {
            let size = self.layout.history as u64;
            let usage = BufferUsages::MAP_READ | BufferUsages::COPY_DST;
            let readback = self.gpu.buffer(size, usage)?;
            let committed = &self.histories[1 - self.trial];
            self.gpu
                .submit(|e| e.copy_buffer_to_buffer(committed, 0, &readback, 0, size))?;
            let history = self.gpu.read(&readback, self.layout.history / 4)?;
            restore_history(&mut self.state, &history)?;
            self.complete = true;
        }
        Ok(&self.state)
    }

    /// The particles after the last successful run, without a GPU access.
    pub fn particles(&self) -> &[Particle] {
        self.state.particles()
    }

    pub fn time(&self) -> f64 {
        self.state.time()
    }

    /// Prescribe the motion of a mesh, as
    /// [on the CPU](chrono_rs::dem::Dem::set_mesh_motion).
    pub fn set_mesh_motion(
        &mut self,
        id: usize,
        frame: Frame,
        velocity: Vec3,
        angular_velocity: Vec3,
    ) -> bool {
        self.state
            .set_mesh_motion(id, frame, velocity, angular_velocity)
    }

    /// Advance one step of `dt` seconds. See [Dem::run].
    pub fn step(&mut self, dt: f64) -> Result<(), Error> {
        self.run(dt, 1)
    }

    /// Advance by 1 to [MAX_STEPS] steps of `dt` seconds with one readback.
    /// Loads describe the last step. A failure leaves the whole state
    /// unchanged, and the solver can continue with a smaller step.
    pub fn run(&mut self, dt: f64, steps: usize) -> Result<(), Error> {
        let batch = Batch::new(&self.state, dt, steps)?;
        let gpu = &self.gpu;
        gpu.write(&self.parameters, 0, &batch.parameters)?;
        gpu.write(&self.states[0], 0, &batch.state)?;
        gpu.write(&self.walls, self.layout.spheres as u64, &batch.spheres)?;
        gpu.write(&self.walls, self.layout.samples as u64, &batch.samples)?;
        self.submit(steps)?;
        let readback = gpu.read(&self.readback, self.layout.readback / 4)?;
        batch.finish(&mut self.state, &readback)?;
        if self.histories.len() == 2 {
            self.trial = 1 - self.trial;
            self.complete = false;
        }
        Ok(())
    }

    // The command order is part of the contract in chrono_rs::dem::device.
    // dem-gpu.mjs records the same commands.
    fn submit(&self, steps: usize) -> Result<(), Error> {
        let update = |pass: &mut ComputePass| {
            if let Some((pipeline, bindings)) = &self.spheres {
                pass.set_pipeline(pipeline);
                pass.set_bind_group(0, bindings, &[]);
                pass.dispatch_workgroups(1, 1, 1);
            }
        };
        for start in (0..steps).step_by(self.layout.chunk) {
            let end = steps.min(start + self.layout.chunk);
            self.gpu.submit(|encoder| {
                if start == 0 {
                    // Retry from the last successful run even when a failed one
                    // left a partial history in the trial copy.
                    if let [a, b] = &self.histories[..] {
                        let (from, to) = if self.trial == 0 { (b, a) } else { (a, b) };
                        encoder.copy_buffer_to_buffer(from, 0, to, 0, from.size());
                    }
                }
                let mut pass = encoder.begin_compute_pass(&Default::default());
                if start == 0 {
                    update(&mut pass);
                }
                for step in start..end {
                    for (k, (pipeline, bindings)) in self.broadphase.iter().enumerate() {
                        pass.set_pipeline(pipeline);
                        pass.set_bind_group(0, &bindings[step % 2], &[]);
                        // scanCells is one workgroup.
                        let groups = if k == 1 { 1 } else { self.layout.groups };
                        pass.dispatch_workgroups(groups as u32, 1, 1);
                    }
                    pass.set_pipeline(&self.main);
                    pass.set_bind_group(0, &self.bindings[self.trial][step % 2], &[]);
                    pass.dispatch_workgroups(self.layout.groups as u32, 1, 1);
                    update(&mut pass);
                }
                drop(pass);
                if end == steps {
                    let last = &self.states[steps % 2];
                    let (state, prefix) = (last.size(), self.layout.prefix as u64);
                    let loads = self.layout.mesh_loads as u64;
                    let rest = self.layout.triangles as u64 - loads;
                    encoder.copy_buffer_to_buffer(last, 0, &self.readback, 0, state);
                    encoder.copy_buffer_to_buffer(&self.walls, 0, &self.readback, state, prefix);
                    if rest > 0 {
                        let to = state + prefix;
                        encoder.copy_buffer_to_buffer(&self.walls, loads, &self.readback, to, rest);
                    }
                }
            })?;
        }
        Ok(())
    }
}
