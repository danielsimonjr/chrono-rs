//! Products on compact 3 by 2 matrices, the kernels of `matrix.wgsl`.

use crate::{Error, Gpu, Kernel};
use chrono_rs::multicore_math::Rectangular;
use wgpu::BufferUsages;

const SOURCE: &str = include_str!("../shaders/matrix.wgsl");

/// Evaluate a batch of products. The record layout and the validation follow
/// [Rectangular::apply_f32]. The GPU may fuse a multiplication with an
/// addition, so a result can differ from the CPU in the last bits. Relative to
/// the larger of one and the exact value, expect errors up to 4 × 10⁻⁶.
///
/// One batch can hold 4,194,240 records, 65,535 workgroups of 64.
pub fn rectangular(
    gpu: &Gpu,
    op: Rectangular,
    left: &[f32],
    right: &[f32],
) -> Result<Vec<f32>, Error> {
    let (a, b, c) = op.widths();
    let count = left.len() / a;
    if !left.len().is_multiple_of(a) || right.len() != count * b {
        return Err(Error::InvalidInput("matrix batch length"));
    }
    if !left.iter().chain(right).all(|v| v.is_finite()) {
        return Err(Error::InvalidInput("nonfinite matrix entry"));
    }
    if count == 0 {
        return Ok(Vec::new());
    }
    let groups = u32::try_from(count.div_ceil(64))
        .ok()
        .filter(|&n| n <= gpu.device().limits().max_compute_workgroups_per_dimension)
        .ok_or(Error::TooLarge("matrix batch"))?;
    let entry = match op {
        Rectangular::MultiplyVector => "multiplyVector",
        Rectangular::SymmetricMultiply => "symmetricMultiply",
        Rectangular::TransposeProduct => "transposeProduct",
        Rectangular::Conjugate => "conjugate",
    };
    let pipeline = gpu.pipeline(Kernel {
        source: SOURCE,
        entry,
    })?;
    let size = 4 * (count * c) as u64;
    let output = gpu.buffer(size, BufferUsages::STORAGE | BufferUsages::COPY_SRC)?;
    let readback = gpu.buffer(size, BufferUsages::MAP_READ | BufferUsages::COPY_DST)?;
    let (left, right) = (gpu.upload(left)?, gpu.upload(right)?);
    let bindings = gpu.bind(&pipeline, &[(0, &left), (1, &right), (2, &output)])?;
    gpu.dispatch(&pipeline, &bindings, groups)?;
    gpu.submit(|encoder| encoder.copy_buffer_to_buffer(&output, 0, &readback, 0, size))?;
    let result = gpu.read(&readback, count * c)?;
    if result.iter().all(|v| v.is_finite()) {
        Ok(result)
    } else {
        Err(Error::NonFinite)
    }
}
