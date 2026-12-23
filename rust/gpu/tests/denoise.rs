//! The denoiser of denoise.wgsl against the f64 filter of chrono_rs.
mod common;
use chrono_gpu::{denoise::denoise, Error, Gpu, Options};
use chrono_rs::{
    camera::{Denoiser, MAX_PASSES},
    math::Vec3,
    rays::ColorPixel,
};

// The f32 kernel rounds each weight and sum; after eight passes the colors
// agree to this part of the larger of 1 and their size.
const F32: f64 = 1e-4;

// A noisy image of two materials split by a slanted edge, on two faces
// split by a horizontal edge.
fn image(width: usize, height: usize) -> Vec<ColorPixel> {
    (0..width * height)
        .map(|i| {
            let (x, y) = ((i % width) as f64, (i / width) as f64);
            let left = 2. * x < y + width as f64 / 2.;
            let noise = ((i * 2_654_435_761) % 1000) as f64 / 1000.;
            ColorPixel {
                color: Vec3::new(noise, 0.5 * noise, if left { 0.2 } else { 0.9 }),
                albedo: if left {
                    Vec3::splat(0.2)
                } else {
                    Vec3::new(0.9, 0.5, 0.1)
                },
                normal: if 2. * y < height as f64 {
                    Vec3::Z
                } else {
                    Vec3::X
                },
                ..ColorPixel::default()
            }
        })
        .collect()
}

#[test]
fn the_gpu_filters_as_the_cpu() {
    let Some(gpu) = common::gpu() else { return };
    for (width, height) in [(1, 1), (7, 5), (64, 48), (301, 7)] {
        let pixels = image(width, height);
        for denoiser in [
            Denoiser::default(),
            Denoiser {
                passes: MAX_PASSES,
                ..Denoiser::default()
            },
            Denoiser {
                passes: 1,
                sigma_albedo: f64::INFINITY,
                sigma_normal: f64::INFINITY,
                ..Denoiser::default()
            },
        ] {
            let mut cpu = pixels.clone();
            denoiser.apply(width, height, &mut cpu).unwrap();
            let colors = denoise(&gpu, &denoiser, width, height, &pixels).unwrap();
            let worst = (cpu.iter().zip(&colors))
                .map(|(c, g)| (c.color - *g).norm() / c.color.norm().max(1.))
                .fold(0., f64::max);
            assert!(worst <= F32, "{width}x{height} {denoiser:?}: {worst:e}");
        }
    }
}

#[test]
fn invalid_input_is_refused() {
    let Some(gpu) = common::gpu() else { return };
    let pixels = image(4, 3);
    let base = Denoiser::default();
    for (denoiser, width) in [
        (Denoiser { passes: 0, ..base }, 4),
        (
            Denoiser {
                sigma_color: f64::NAN,
                ..base
            },
            4,
        ),
        (base, 5),
        (
            Denoiser {
                sigma_color: 1e-200,
                ..base
            },
            4,
        ),
    ] {
        assert!(matches!(
            denoise(&gpu, &denoiser, width, 3, &pixels),
            Err(Error::InvalidInput(_))
        ));
    }
    let mut bad = pixels.clone();
    bad[2].color.y = f64::INFINITY;
    assert!(matches!(
        denoise(&gpu, &base, 4, 3, &bad),
        Err(Error::InvalidInput(_))
    ));
    // The device still works after a refusal.
    assert_eq!(denoise(&gpu, &base, 4, 3, &pixels).unwrap().len(), 12);
}

#[test]
fn a_lost_device_is_an_error() {
    if common::gpu().is_none() {
        return;
    }
    // A device of its own: the shared one serves the other tests.
    let gpu = Gpu::new(Options::from_env().unwrap()).unwrap();
    let pixels = image(4, 3);
    assert!(denoise(&gpu, &Denoiser::default(), 4, 3, &pixels).is_ok());
    // A destroyed device fails like a reset one: every later call returns an
    // error and none panics. wgpu reports the destroyed buffers as invalid.
    gpu.device().destroy();
    for _ in 0..2 {
        let result = denoise(&gpu, &Denoiser::default(), 4, 3, &pixels);
        assert!(
            matches!(result, Err(Error::Lost(_) | Error::Validation(_))),
            "{result:?}"
        );
    }
}
