//! The device layer with a kernel that belongs to the test.
mod common;
use chrono_gpu::{wgpu::BufferUsages, Error, Gpu, Kernel, Options};

const SUM: Kernel = Kernel {
    source: include_str!("sum.wgsl"),
    entry: "main",
};

fn sum(gpu: &Gpu, values: &[f32], scale: f32) -> Result<f64, Error> {
    let blocks = values.len().div_ceil(256);
    let size = 4 * blocks as u64;
    let input = gpu.upload(values)?;
    let output = gpu.buffer(size, BufferUsages::STORAGE | BufferUsages::COPY_SRC)?;
    let params = gpu.buffer(8, BufferUsages::UNIFORM | BufferUsages::COPY_DST)?;
    let readback = gpu.buffer(size, BufferUsages::MAP_READ | BufferUsages::COPY_DST)?;
    gpu.write(&params, 0, &[values.len() as f32, scale])?;
    let pipeline = gpu.pipeline(SUM)?;
    let bindings = gpu.bind(&pipeline, &[(0, &input), (1, &output), (2, &params)])?;
    gpu.dispatch(&pipeline, &bindings, blocks.div_ceil(64) as u32)?;
    gpu.submit(|encoder| encoder.copy_buffer_to_buffer(&output, 0, &readback, 0, size))?;
    Ok(gpu
        .read(&readback, blocks)?
        .iter()
        .map(|&v| f64::from(v))
        .sum())
}

#[test]
fn sum_matches_the_cpu() {
    let Some(gpu) = common::gpu() else { return };
    for count in [1, 255, 256, 257, 100_003] {
        // Small integers have exact f32 sums.
        let values: Vec<f32> = (0..count).map(|i| ((7 * i) % 23) as f32 - 11.).collect();
        let expected: f64 = values.iter().map(|&v| 0.5 * f64::from(v)).sum();
        for _ in 0..2 {
            assert_eq!(sum(&gpu, &values, 0.5), Ok(expected), "{count} values");
        }
    }
}

#[test]
fn failures_return_errors_and_keep_the_device() {
    let Some(gpu) = common::gpu() else { return };
    let invalid = |source| gpu.pipeline(Kernel { source, ..SUM });
    for source in ["fn main( {", "@compute @workgroup_size(512) fn main() {}"] {
        assert!(matches!(invalid(source), Err(Error::Validation(_))));
    }
    let missing = Kernel {
        entry: "absent",
        ..SUM
    };
    assert!(matches!(gpu.pipeline(missing), Err(Error::Validation(_))));
    let pipeline = gpu.pipeline(SUM).unwrap();
    let input = gpu.upload(&[1.; 4]).unwrap();
    assert!(matches!(
        gpu.bind(&pipeline, &[(0, &input)]),
        Err(Error::Validation(_))
    ));
    // A storage buffer needs the MAP_READ usage for a readback.
    assert!(matches!(gpu.read(&input, 4), Err(Error::Validation(_))));
    assert!(matches!(gpu.read(&input, 5), Err(Error::InvalidInput(_))));
    assert_eq!(gpu.read(&input, 0), Ok(vec![]));
    let beyond = gpu.device().limits().max_buffer_size + 4;
    assert!(gpu.buffer(beyond, BufferUsages::STORAGE).is_err());
    assert!(matches!(
        gpu.write(&input, 8, &[0.; 4]),
        Err(Error::Validation(_))
    ));
    // Every failure above leaves the device ready for work.
    assert_eq!(sum(&gpu, &[1., 2., 3.], 1.), Ok(6.));
}

#[test]
fn an_empty_search_reports_no_adapter() {
    let options = Options {
        backends: chrono_gpu::wgpu::Backends::empty(),
        ..Options::default()
    };
    let error = Gpu::new(options).unwrap_err();
    assert!(matches!(error, Error::NoAdapter(_)), "{error}");
}
