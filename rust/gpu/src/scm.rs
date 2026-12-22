//! SCM soil contact at hit nodes with `scm.wgsl`, the GPU form of
//! [chrono_rs::soil::Node::step] over many nodes: the per-hit kernel of
//! `SCMLoader::ComputeContactForcesGpu`.

use crate::{Error, Gpu, Kernel};
use chrono_rs::soil::{
    device::{self, OUTPUTS, PARAMETERS},
    Contact, Node, Soil, Stress,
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
/// power `pow(sinkage, n)` of WGSL carries a relative error of some 1e-6;
/// `tests/scm.rs` bounds each output by 1e-5 of the largest value of its kind
/// (2.6e-6 measured on llvmpipe).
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
