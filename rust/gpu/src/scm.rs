//! SCM soil contact at hit nodes with `scm.wgsl`, the GPU form of
//! [chrono_rs::soil::Node::step] over many nodes: the per-hit kernel of
//! `SCMLoader::ComputeContactForcesGpu`.

use crate::{Error, Gpu, Kernel};
use chrono_rs::{
    physics::Body,
    scm::{Grid, Stats},
    soil::{
        device::{self, OUTPUTS, PARAMETERS},
        Contact, Node, Soil, Stress,
    },
};
use wgpu::BufferUsages;

const SOURCE: &str = include_str!("../shaders/scm.wgsl");

/// Advance every node of `hits` by one step of `dt` seconds, as
/// [Node::step] does for each, and return the new history and the stresses
/// in the order of `hits`. Values enter and leave in f64 and in the units of
/// [chrono_rs::soil].
///
/// # Precision
///
/// The kernel calculates in f32, and the inputs round to f32. The Bekker
/// power `pow(sinkage, n)` of WGSL carried 4e-7 in the tests; its a-priori
/// bound was not checked against the WGSL specification. The plastic
/// sinkage is stored in f32, so the
/// elastic sinkage and the elastic pressure are off by half an f32 spacing of
/// the sinkage s: up to 2^-24 E s / p of their values, for the elastic
/// modulus E and the pressure p. `tests/scm.rs` bounds each output by 1e-5 of
/// the largest value of its kind (2.6e-6 measured on llvmpipe) for soils
/// with E s / p below some 170;
/// a stiffer soil loses more digits of its elastic sinkage.
pub fn contact(
    gpu: &Gpu,
    soil: &Soil,
    dt: f64,
    hits: &[(Node, Contact)],
) -> Result<Vec<(Node, Stress)>, Error> {
    let setup = device::pack(soil, dt, hits)?;
    let limits = gpu.device().limits();
    let bytes = 4 * setup.hits.len() as u64;
    if bytes > limits.max_storage_buffer_binding_size
        || setup.groups() > limits.max_compute_workgroups_per_dimension as usize
    {
        return Err(Error::TooLarge("SCM hit count"));
    }
    let pipeline = gpu.pipeline(Kernel {
        source: SOURCE,
        entry: "soilContact",
    })?;
    let uniform = gpu.buffer(
        4 * PARAMETERS as u64,
        BufferUsages::UNIFORM | BufferUsages::COPY_DST,
    )?;
    gpu.write(&uniform, 0, &setup.parameters)?;
    let input = gpu.upload(&setup.hits)?;
    let floats = OUTPUTS * setup.count;
    let output = gpu.buffer(
        4 * floats as u64,
        BufferUsages::STORAGE | BufferUsages::COPY_SRC,
    )?;
    let readback = gpu.buffer(
        4 * floats as u64,
        BufferUsages::MAP_READ | BufferUsages::COPY_DST,
    )?;
    let bindings = gpu.bind(&pipeline, &[(0, &uniform), (1, &input), (2, &output)])?;
    gpu.dispatch(&pipeline, &bindings, setup.groups() as u32)?;
    gpu.submit(|encoder| {
        encoder.copy_buffer_to_buffer(&output, 0, &readback, 0, 4 * floats as u64)
    })?;
    Ok(device::unpack(&gpu.read(&readback, floats)?, hits)?)
}

/// One step of `grid` under `bodies`, `dt` seconds long, with [contact] as
/// the soil law of the hit nodes: [Grid::step_with] runs the ray cast, the
/// patches and the body loads in f64 on the CPU and sends the hits of each
/// soil to the GPU. The loads are applied to `bodies`. A rejected step
/// leaves `grid` and `bodies` unchanged; the error of the GPU, or
/// [Error::InvalidInput] for a step that the grid rejects.
///
/// Every step runs on the GPU; [step_on] follows the back-end of the grid.
pub fn step(gpu: &Gpu, grid: &mut Grid, bodies: &mut [Body], dt: f64) -> Result<Stats, Error> {
    let mut failure = None;
    let stats = grid.step_with(bodies, dt, &mut |soil, dt, hits| {
        contact(gpu, soil, dt, hits)
            .map_err(|e| failure = Some(e))
            .ok()
    });
    match (stats, failure) {
        (Some(stats), _) => Ok(stats),
        (None, Some(e)) => Err(e),
        (None, None) => Err(Error::InvalidInput("SCM step")),
    }
}

/// One step of `grid` under `bodies` with the contact-force back-end of
/// [Grid::set_contact_force_backend] (`SCMTerrain::SetContactForceBackend`):
/// [contact] for a step that qualifies for the GPU, and the CPU for every
/// other step and for one that the GPU cannot do.
/// [Grid::contact_force_gpu_steps] counts the former. `None` for a step that
/// the grid rejects, with `grid` and `bodies` unchanged.
pub fn step_on(gpu: &Gpu, grid: &mut Grid, bodies: &mut [Body], dt: f64) -> Option<Stats> {
    grid.step_on(bodies, dt, &mut |soil, dt, hits| {
        contact(gpu, soil, dt, hits).ok()
    })
}
