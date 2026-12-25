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
    // Use a separate device, because the last fault goes to any thread.
    let Some(_) = common::gpu() else { return };
    let gpu = Gpu::new(Options::from_env().unwrap()).unwrap();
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
    // An error outside a scope reaches the next one instead of a panic.
    let device = gpu.device();
    let _ = device.create_buffer(&chrono_gpu::wgpu::BufferDescriptor {
        label: None,
        size: beyond,
        usage: BufferUsages::STORAGE,
        mapped_at_creation: false,
    });
    assert!(gpu.scope(|| ()).is_err());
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

// The compilation of a large kernel takes long. A second one is a waste.
#[test]
fn threads_compile_a_kernel_once() {
    let Some(_) = common::gpu() else { return };
    let gpu = Gpu::new(Options::from_env().unwrap()).unwrap();
    let start = std::sync::Barrier::new(8);
    let compile = || {
        start.wait();
        gpu.pipeline(SUM).unwrap()
    };
    let pipelines = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..8).map(|_| scope.spawn(compile)).collect();
        threads
            .into_iter()
            .map(|t| t.join().unwrap())
            .collect::<Vec<_>>()
    });
    assert!(pipelines.iter().all(|pipeline| *pipeline == pipelines[0]));
}

// A poll in one thread can take the readback callback of another thread and
// call it after the other thread has finished its own poll.
#[test]
fn threads_share_a_device() {
    let Some(gpu) = common::gpu() else { return };
    std::thread::scope(|scope| {
        for thread in 0..8 {
            let gpu = gpu.clone();
            scope.spawn(move || {
                let usage = BufferUsages::MAP_READ | BufferUsages::COPY_DST;
                let buffer = gpu.buffer(16, usage).unwrap();
                for round in 0..200 {
                    let data = [thread as f32, round as f32, 0., 1.];
                    gpu.write(&buffer, 0, &data).unwrap();
                    gpu.submit(|_| {}).unwrap();
                    assert_eq!(gpu.read(&buffer, 4).unwrap(), data);
                }
            });
        }
    });
}

// The Vulkan loader walks its list of instances and devices without a lock while it
// loads the functions of a new device. A thread that opened a device while another
// thread was at another stage of its own open ended the process. Each thread opens
// and closes its devices at its own pace, so the stages overlap.
#[test]
fn threads_open_devices_at_the_same_time() {
    let Some(_) = common::gpu() else { return };
    std::thread::scope(|scope| {
        for thread in 0..6 {
            scope.spawn(move || {
                for round in 0..10 {
                    let gpu = Gpu::new(Options::from_env().unwrap()).unwrap();
                    let value = (10 * thread + round) as f32;
                    assert_eq!(sum(&gpu, &[value, 1., 2.], 1.), Ok(f64::from(value) + 3.));
                }
            });
        }
    });
}
