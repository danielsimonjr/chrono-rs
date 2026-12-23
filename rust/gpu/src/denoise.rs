//! The edge-avoiding à-trous denoiser of [chrono_rs::camera::Denoiser] with
//! `denoise.wgsl`, one dispatch per pass.

use crate::{Error, Gpu, Kernel};
use chrono_rs::{camera::Denoiser, math::Vec3, rays::ColorPixel};
use wgpu::BufferUsages;

const SOURCE: &str = include_str!("../shaders/denoise.wgsl");

/// Filter the linear colors of an image as [Denoiser::apply] does, in f32.
/// The result is the colors, rows from the bottom. `exp` and fused products
/// on the GPU differ from the f64 filter in the last bits of f32.
///
/// One image can hold 4,194,240 pixels, 65,535 workgroups of 64.
pub fn denoise(
    gpu: &Gpu,
    denoiser: &Denoiser,
    width: usize,
    height: usize,
    pixels: &[ColorPixel],
) -> Result<Vec<Vec3>, Error> {
    if !denoiser.accepts(width, height, pixels) {
        return Err(Error::InvalidInput(
            "denoiser, image size or nonfinite pixel",
        ));
    }
    let schedule = denoiser.schedule().ok_or(Error::InvalidInput("denoiser"))?;
    let groups = u32::try_from(pixels.len().div_ceil(64))
        .ok()
        .filter(|&n| n <= gpu.device().limits().max_compute_workgroups_per_dimension)
        .ok_or(Error::TooLarge("denoised image"))?;
    let (w, h) = (u32::try_from(width), u32::try_from(height));
    let (Ok(w), Ok(h)) = (w, h) else {
        return Err(Error::TooLarge("denoised image"));
    };
    let vector = |v: Vec3| [v.x as f32, v.y as f32, v.z as f32, 0.];
    let guide: Vec<f32> = (pixels.iter())
        .flat_map(|p| vector(p.albedo).into_iter().chain(vector(p.normal)))
        .collect();
    let colors: Vec<f32> = pixels.iter().flat_map(|p| vector(p.color)).collect();
    let pipeline = gpu.pipeline(Kernel {
        source: SOURCE,
        entry: "atrous",
    })?;
    let size = 4 * colors.len() as u64;
    let usage = BufferUsages::STORAGE | BufferUsages::COPY_SRC | BufferUsages::COPY_DST;
    let guide = gpu.upload(&guide)?;
    let mut buffers = [gpu.buffer(size, usage)?, gpu.buffer(size, usage)?];
    gpu.write(&buffers[0], 0, &colors)?;
    for pass in &schedule {
        let mut bytes = Vec::with_capacity(32);
        for word in [w, h, pass.step as u32, 0] {
            bytes.extend(word.to_le_bytes());
        }
        for value in [pass.color, pass.albedo, pass.normal, 0.] {
            bytes.extend((value as f32).to_le_bytes());
        }
        let parameters = gpu.buffer(32, BufferUsages::STORAGE | BufferUsages::COPY_DST)?;
        gpu.write_bytes(&parameters, 0, &bytes)?;
        let bindings = gpu.bind(
            &pipeline,
            &[
                (0, &parameters),
                (1, &guide),
                (2, &buffers[0]),
                (3, &buffers[1]),
            ],
        )?;
        gpu.dispatch(&pipeline, &bindings, groups)?;
        buffers.swap(0, 1);
    }
    let readback = gpu.buffer(size, BufferUsages::MAP_READ | BufferUsages::COPY_DST)?;
    gpu.submit(|encoder| encoder.copy_buffer_to_buffer(&buffers[0], 0, &readback, 0, size))?;
    let values = gpu.read(&readback, colors.len())?;
    if !values.iter().all(|v| v.is_finite()) {
        return Err(Error::NonFinite);
    }
    Ok(values
        .as_chunks::<4>()
        .0
        .iter()
        .map(|v| Vec3::new(v[0].into(), v[1].into(), v[2].into()))
        .collect())
}
