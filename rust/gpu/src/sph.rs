//! Weakly compressible SPH rates and particle shifting with `sph.wgsl`, the
//! GPU form of [chrono_rs::sph::cfd] and [chrono_rs::sph::shifting].

use crate::{Error, Gpu, Kernel};
use chrono_rs::{
    math::Vec3,
    sph::{
        boundary::{self, Markers, Method, Output, Problem},
        cfd::{self, Rates},
        device::{self, BoundarySetup, Setup, PARAMETERS},
        shifting,
    },
};
use std::sync::atomic::{AtomicBool, Ordering};
use wgpu::{BindGroup, Buffer, BufferUsages, ComputePipeline};

const SOURCE: &str = include_str!("../shaders/sph.wgsl");

/// A marker state and its neighbor lists on a GPU.
///
/// [Sph::rates] evaluates CfdCalcRHS_D for every marker and [Sph::shifts] the
/// shifting velocity of Calc_Shifting_D. Values enter and leave in f64 and in
/// the units of [chrono_rs::sph::cfd].
///
/// # Precision
///
/// The kernels calculate in f32. A rate is a sum of pair terms that cancel, and
/// the shader adds an error of some 10 roundings (6e-7) of the sum of their
/// magnitudes, not of the rate. The inputs round to f32 too, which changes a
/// separation by the ratio of the coordinates to the spacing: this part is
/// larger for a state of many spacings, so choose an origin near the markers.
/// The block of 20 x 20 x 10 markers in `tests/sph.rs` has a total error of 5e-6
/// of its largest rate, 2e-5 of its largest acceleration step and 4e-5 of its
/// largest shift.
#[derive(Debug)]
pub struct Sph {
    gpu: Gpu,
    count: usize,
    groups: u32,
    rates_pipeline: ComputePipeline,
    rates_bindings: BindGroup,
    shift: Option<(ComputePipeline, BindGroup)>,
    rates: Buffer,
    shifts: Buffer,
    readback: Buffer,
    // Whether the rates buffer holds a position divergence.
    divergence: AtomicBool,
}

impl Sph {
    /// Upload a state. `start` holds the `n + 1` offsets of the neighbor lists
    /// in `list`, and each list starts with the marker itself. With `shift`,
    /// [Sph::shifts] becomes available; its parameters must share the kernel,
    /// h, support multiple, marker mass, minimum distance and periods of `p`.
    /// The consistent operators are not available on the GPU.
    pub fn new(
        gpu: &Gpu,
        p: &cfd::Params,
        shift: Option<&shifting::Params>,
        state: &cfd::State,
        start: &[u32],
        list: &[u32],
    ) -> Result<Self, Error> {
        let setup = device::pack(p, shift, state, start, list)?;
        let Setup {
            count,
            parameters,
            position,
            velocity,
            rho_pres_mu,
            neighbors,
        } = &setup;
        let limits = gpu.device().limits();
        let largest = 4 * neighbors.len().max(8 * count);
        if largest as u64 > limits.max_storage_buffer_binding_size
            || setup.groups() > limits.max_compute_workgroups_per_dimension as usize
        {
            return Err(Error::TooLarge("SPH marker or neighbor count"));
        }
        let kernel = |entry| {
            gpu.pipeline(Kernel {
                source: SOURCE,
                entry,
            })
        };
        let rates_pipeline = kernel("cfdRates")?;
        let uniform = gpu.buffer(
            4 * PARAMETERS as u64,
            BufferUsages::UNIFORM | BufferUsages::COPY_DST,
        )?;
        gpu.write(&uniform, 0, parameters)?;
        let inputs = [
            gpu.upload(position)?,
            gpu.upload(velocity)?,
            gpu.upload(rho_pres_mu)?,
            gpu.upload(neighbors)?,
        ];
        let output = BufferUsages::STORAGE | BufferUsages::COPY_DST | BufferUsages::COPY_SRC;
        let rates = gpu.buffer(32 * *count as u64, output)?;
        let shifts = gpu.buffer(16 * *count as u64, output)?;
        let readback = gpu.buffer(
            32 * *count as u64,
            BufferUsages::MAP_READ | BufferUsages::COPY_DST,
        )?;
        let mut buffers = vec![(0, &uniform)];
        buffers.extend((1..).zip(&inputs));
        buffers.push((5, &rates));
        let rates_bindings = gpu.bind(&rates_pipeline, &buffers)?;
        let shift = match shift {
            Some(_) => {
                let pipeline = kernel("shifting")?;
                buffers.push((6, &shifts));
                let bindings = gpu.bind(&pipeline, &buffers)?;
                Some((pipeline, bindings))
            }
            None => None,
        };
        Ok(Self {
            gpu: gpu.clone(),
            count: *count,
            groups: setup.groups() as u32,
            rates_pipeline,
            rates_bindings,
            shift,
            rates,
            shifts,
            readback,
            divergence: AtomicBool::new(false),
        })
    }

    /// The number of markers.
    pub fn count(&self) -> usize {
        self.count
    }

    fn read(&self, buffer: &Buffer, floats: usize) -> Result<Vec<f32>, Error> {
        self.gpu.submit(|encoder| {
            encoder.copy_buffer_to_buffer(buffer, 0, &self.readback, 0, 4 * floats as u64);
        })?;
        self.gpu.read(&self.readback, floats)
    }

    /// CfdCalcRHS_D for every marker. The rates stay on the device for
    /// [Sph::shifts_after_rates].
    pub fn rates(&self) -> Result<Vec<Rates>, Error> {
        self.gpu
            .dispatch(&self.rates_pipeline, &self.rates_bindings, self.groups)?;
        self.divergence.store(true, Ordering::Relaxed);
        Ok(device::rates(
            &self.read(&self.rates, 8 * self.count)?,
            self.count,
        )?)
    }

    /// Calc_Shifting_D for every marker, with the position divergence of each
    /// marker. Fails without shifting parameters.
    pub fn shifts(&self, divergence: &[f64]) -> Result<Vec<Vec3>, Error> {
        if divergence.len() != self.count {
            return Err(Error::InvalidInput("SPH divergence length"));
        }
        // The shader reads the divergence from the second half of the rates.
        let mut aux = Vec::with_capacity(4 * self.count);
        for &d in divergence {
            let x = d as f32;
            if !x.is_finite() {
                return Err(Error::InvalidInput("SPH divergence"));
            }
            aux.extend([0., x, 0., 0.]);
        }
        self.gpu.write(&self.rates, 16 * self.count as u64, &aux)?;
        self.divergence.store(true, Ordering::Relaxed);
        self.shifts_after_rates()
    }

    /// Calc_Shifting_D for every marker with the divergence that the device
    /// holds, without a round trip through the host: that of the last
    /// [Sph::rates] or [Sph::shifts]. Fails before the first of these calls.
    pub fn shifts_after_rates(&self) -> Result<Vec<Vec3>, Error> {
        let (pipeline, bindings) = self
            .shift
            .as_ref()
            .ok_or(Error::InvalidInput("SPH shifting parameters"))?;
        if !self.divergence.load(Ordering::Relaxed) {
            return Err(Error::InvalidInput("no SPH divergence on the device"));
        }
        self.gpu.dispatch(pipeline, bindings, self.groups)?;
        Ok(device::shifts(
            &self.read(&self.shifts, 4 * self.count)?,
            self.count,
        )?)
    }
}

/// The boundary kernels of `sph.wgsl` on a GPU: calcKernelSupport_D and the
/// Adami or Holmes extrapolation onto the boundary markers, the GPU form of
/// [chrono_rs::sph::boundary::apply]. Values enter and leave in f64.
///
/// # Precision
///
/// Every result is a weighted mean over the fluid neighbors. Its f32 error
/// stays within 32 roundings of the mean of the magnitudes of the terms,
/// each weighted with w + W(0) rather than w because a kernel value near the
/// edge of the support has an error of a few roundings of W(0)
/// (`tests/sph_boundary.rs` states the bound), plus the rounding of the
/// inputs to f32.
#[derive(Debug)]
pub struct SphBoundary {
    gpu: Gpu,
    count: usize,
    groups: u32,
    holmes: bool,
    support_pass: (ComputePipeline, BindGroup),
    boundary_pass: (ComputePipeline, BindGroup),
    support: Buffer,
    output: Buffer,
    readback: Buffer,
}

impl SphBoundary {
    /// Upload a state for one method and problem. `start` holds the `n + 1`
    /// offsets of the neighbor lists in `list`, and each list starts with the
    /// marker itself.
    pub fn new(
        gpu: &Gpu,
        p: &boundary::Params,
        method: Method,
        problem: Problem,
        markers: &Markers,
        start: &[u32],
        list: &[u32],
    ) -> Result<Self, Error> {
        let BoundarySetup { setup, extra } =
            device::pack_boundary(p, method, problem, markers, start, list)?;
        let count = setup.count;
        let limits = gpu.device().limits();
        let largest = 4 * setup.neighbors.len().max(16 * count);
        if largest as u64 > limits.max_storage_buffer_binding_size
            || setup.groups() > limits.max_compute_workgroups_per_dimension as usize
        {
            return Err(Error::TooLarge("SPH marker or neighbor count"));
        }
        let kernel = |entry| {
            gpu.pipeline(Kernel {
                source: SOURCE,
                entry,
            })
        };
        let uniform = gpu.buffer(
            4 * PARAMETERS as u64,
            BufferUsages::UNIFORM | BufferUsages::COPY_DST,
        )?;
        gpu.write(&uniform, 0, &setup.parameters)?;
        let [position, velocity, rho_pres_mu, neighbors, extra] = [
            &setup.position,
            &setup.velocity,
            &setup.rho_pres_mu,
            &setup.neighbors,
            &extra,
        ]
        .map(|v| gpu.upload(v));
        let (position, velocity, rho_pres_mu, neighbors, extra) =
            (position?, velocity?, rho_pres_mu?, neighbors?, extra?);
        let storage = BufferUsages::STORAGE | BufferUsages::COPY_DST | BufferUsages::COPY_SRC;
        let support = gpu.buffer(16 * count as u64, storage)?;
        let output = gpu.buffer(64 * count as u64, storage)?;
        let readback = gpu.buffer(
            64 * count as u64,
            BufferUsages::MAP_READ | BufferUsages::COPY_DST,
        )?;
        let pipeline = kernel("kernelSupport")?;
        let bindings = gpu.bind(
            &pipeline,
            &[
                (0, &uniform),
                (1, &position),
                (3, &rho_pres_mu),
                (4, &neighbors),
                (8, &support),
            ],
        )?;
        let support_pass = (pipeline, bindings);
        let pipeline = kernel("boundary")?;
        let bindings = gpu.bind(
            &pipeline,
            &[
                (0, &uniform),
                (1, &position),
                (2, &velocity),
                (3, &rho_pres_mu),
                (4, &neighbors),
                (7, &extra),
                (8, &support),
                (9, &output),
            ],
        )?;
        Ok(Self {
            gpu: gpu.clone(),
            count,
            groups: setup.groups() as u32,
            holmes: method == Method::Holmes,
            support_pass,
            boundary_pass: (pipeline, bindings),
            support,
            output,
            readback,
        })
    }

    /// The number of markers.
    pub fn count(&self) -> usize {
        self.count
    }

    fn read(&self, buffer: &Buffer, floats: usize) -> Result<Vec<f32>, Error> {
        self.gpu.submit(|encoder| {
            encoder.copy_buffer_to_buffer(buffer, 0, &self.readback, 0, 4 * floats as u64);
        })?;
        self.gpu.read(&self.readback, floats)
    }

    /// calcKernelSupport_D for every marker: the sums over all markers and
    /// over markers of the same code.
    pub fn support(&self) -> Result<Vec<[f64; 2]>, Error> {
        let (pipeline, bindings) = &self.support_pass;
        self.gpu.dispatch(pipeline, bindings, self.groups)?;
        Ok(device::kernel_support(
            &self.read(&self.support, 4 * self.count)?,
            self.count,
        )?)
    }

    /// The boundary kernel on every marker (after the support sums for the
    /// Holmes method). Fluid markers keep their state.
    pub fn apply(&self) -> Result<Vec<Output>, Error> {
        if self.holmes {
            let (pipeline, bindings) = &self.support_pass;
            self.gpu.dispatch(pipeline, bindings, self.groups)?;
        }
        let (pipeline, bindings) = &self.boundary_pass;
        self.gpu.dispatch(pipeline, bindings, self.groups)?;
        Ok(device::boundary_state(
            &self.read(&self.output, 16 * self.count)?,
            self.count,
        )?)
    }
}
