//! Weakly compressible SPH rates and particle shifting with `sph.wgsl`, the
//! GPU form of [chrono_rs::sph::cfd] and [chrono_rs::sph::shifting].

use crate::{Error, Gpu, Kernel};
use chrono_rs::{
    math::Vec3,
    sph::{
        cfd::{self, Rates},
        device::{self, Setup, PARAMETERS},
        shifting,
    },
};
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
/// The kernels calculate in f32. Each input rounds to the nearest f32, so
/// choose an origin near the markers. A rate is a sum over the neighbors with
/// cancellation; expect an error of order 1e-5 of the largest rate in the
/// state, not of each rate.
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
        self.shifts_after_rates()
    }

    /// Calc_Shifting_D for every marker with the divergence of the last
    /// [Sph::rates], without a round trip through the host.
    pub fn shifts_after_rates(&self) -> Result<Vec<Vec3>, Error> {
        let (pipeline, bindings) = self
            .shift
            .as_ref()
            .ok_or(Error::InvalidInput("SPH shifting parameters"))?;
        self.gpu.dispatch(pipeline, bindings, self.groups)?;
        Ok(device::shifts(
            &self.read(&self.shifts, 4 * self.count)?,
            self.count,
        )?)
    }
}
