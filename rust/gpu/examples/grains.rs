//! Drop a block of grains on the GPU and on the CPU and compare the time.
//! Run cargo run --release --example grains -- COUNT STEPS
use chrono_gpu::{dem::Dem, Gpu, Options};
use chrono_rs::math::Vec3;
use std::time::Instant;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut arguments = std::env::args().skip(1).map(|v| v.parse::<usize>());
    let count = arguments.next().transpose()?.unwrap_or(4096);
    let steps = arguments.next().transpose()?.unwrap_or(200);

    let half = Vec3::new(2., 2., 2.);
    let gravity = -9.81 * Vec3::Z;
    let mut cpu = chrono_rs::dem::Dem::new(0.05, 0.5, 2e5, 50., gravity, -half, half)
        .ok_or("invalid solver")?;
    for i in 0..count {
        let [x, y, z] = [i % 32, i / 32 % 32, i / 1024].map(|k| 0.1 * k as f64);
        cpu.add_particle(Vec3::new(x - 1.6, y - 1.6, z - 1.95), Vec3::ZERO)
            .ok_or("invalid grain")?;
    }

    let gpu = Gpu::new(Options::from_env()?)?;
    let mut fast = Dem::new(&gpu, cpu.clone())?;
    fast.step(1e-5)?; // compile and warm up
    cpu.step(1e-5).map_err(|e| format!("{e:?}"))?;
    let start = Instant::now();
    fast.run(1e-5, steps)?;
    let gpu_time = start.elapsed();
    let start = Instant::now();
    for _ in 0..steps {
        cpu.step(1e-5).map_err(|e| format!("{e:?}"))?;
    }
    let cpu_time = start.elapsed();
    let difference = fast
        .particles()
        .iter()
        .zip(cpu.particles())
        .map(|(a, b)| (a.position - b.position).norm())
        .fold(0., f64::max);
    println!("{} on {:?}", gpu.info().name, gpu.info().backend);
    println!("{count} grains, {steps} steps: GPU {gpu_time:.2?}, CPU {cpu_time:.2?}");
    println!("floor load {:.3?} N", fast.state()?.wall_forces()[4]);
    println!("largest position difference {difference:.1e} m");
    Ok(())
}
