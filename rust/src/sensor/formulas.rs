//! The filters of `chrono_sensor` that have one formula for CUDA and another
//! one for the other back-ends (Vulkan, Metal and the plain CPU).
use crate::{
    image::{self, CameraNoise},
    lidar::{self, Beam, Cloud, Lidar, Noise, Return, ReturnMode},
    math::Vec3,
    noise::Generator,
};

/// Selects the formula of every filter that differs between the back-ends.
///
/// The functions without this argument keep one of the two: `image::grayscale`
/// and `CameraNoise::apply` are [Formulas::Cuda], the lidar functions are
/// [Formulas::Cpu]. The random numbers always come from the portable generator
/// of this crate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Formulas {
    /// The kernels in `chrono_sensor/cuda`.
    Cuda,
    /// The code that runs when `CHRONO_HAS_OPTIX` is not defined.
    Cpu,
}

// Range of a beam without a return in the CUDA kernels of the first return.
const FAR: f64 = 1e10;

impl Formulas {
    /// The return mode that the reduction applies. CUDA has no kernel for the
    /// last return and calls the one for the mean.
    pub fn mode(self, mode: ReturnMode) -> ReturnMode {
        match (self, mode) {
            (Self::Cuda, ReturnMode::Last) => ReturnMode::Mean,
            _ => mode,
        }
    }

    /// `beam` with the mode of [Formulas::mode].
    pub fn beam(self, beam: Beam) -> Beam {
        Beam {
            mode: self.mode(beam.mode),
            ..beam
        }
    }

    // The echo that CUDA replaces when it has no return.
    fn far(self, mode: ReturnMode) -> Option<usize> {
        match (self, mode) {
            (Self::Cuda, ReturnMode::First) => Some(0),
            (Self::Cuda, ReturnMode::Dual) => Some(1),
            _ => None,
        }
    }

    /// Reduce the samples of one beam along `axis`. The second return is the
    /// first echo of [ReturnMode::Dual]. For a beam without a return, CUDA
    /// reports 10¹⁰ m as the first echo.
    pub fn reduce(self, samples: &[Return], mode: ReturnMode, axis: Vec3) -> Option<[Return; 2]> {
        let mut out = lidar::reduce::reduce(samples, self.mode(mode), axis)?;
        if let Some(hit) = self.far(mode).map(|i| &mut out[i]) {
            missing(hit, axis);
        }
        Some(out)
    }

    /// Change the missing returns of a finished scan like [Formulas::reduce].
    /// Return `None` when the length of the scan is wrong.
    pub fn fill(self, lidar: &Lidar, mode: ReturnMode, scan: &mut [Return]) -> Option<()> {
        let echoes = if mode == ReturnMode::Dual { 2 } else { 1 };
        if scan.len() != echoes * lidar.width * lidar.height {
            return None;
        }
        let Some(echo) = self.far(mode) else {
            return Some(());
        };
        for (i, beam) in scan.chunks_exact_mut(echoes).enumerate() {
            let (azimuth, elevation) = lidar.angles(i % lidar.width, i / lidar.width);
            missing(&mut beam[echo], lidar::ray(azimuth, elevation));
        }
        Some(())
    }

    /// [lidar::point_cloud] with these formulas.
    pub fn point_cloud(
        self,
        scan: &[Return],
        threshold: f64,
        noise: Noise,
        seed: u32,
    ) -> Option<Cloud> {
        lidar::cloud::compact(scan, threshold, noise, seed, |p, i, seed| {
            self.lidar_noise(noise, p, i, seed)
        })
    }

    /// Add noise to one point and its intensity.
    ///
    /// The CPU code skips a point when its intensity is not positive or its
    /// range is at most 10⁻⁷ m, and limits the range to positive values. CUDA
    /// skips intensities and ranges up to 10⁻⁶, computes the angles with a range
    /// that is 10⁻⁶ m too large, and lets a negative range mirror the point.
    pub fn lidar_noise(
        self,
        noise: Noise,
        position: Vec3,
        intensity: f64,
        seed: &mut u32,
    ) -> Option<(Vec3, f64)> {
        if self == Self::Cpu {
            return noise.apply(position, intensity, seed);
        }
        let range = position.norm();
        if !noise.valid() || !range.is_finite() || !intensity.is_finite() {
            return None;
        }
        if intensity <= 1e-6 || range <= 1e-6 {
            return Some((position, intensity));
        }
        let elevation = (position.z / (range + 1e-6)).asin();
        let azimuth = position.x / ((range + 1e-6) * elevation.cos());
        let azimuth = azimuth.clamp(-1., 1.).acos();
        let azimuth = if position.y < 0. { -azimuth } else { azimuth };
        let mut random = Generator(*seed);
        let range = range + noise.range * random.gaussian();
        let azimuth = azimuth + noise.horizontal * random.gaussian();
        let elevation = elevation + noise.vertical * random.gaussian();
        let intensity = intensity + noise.intensity * random.gaussian();
        let position = lidar::ray(azimuth, elevation) * range;
        if !position.is_finite() || !intensity.is_finite() {
            return None;
        }
        *seed = random.0;
        Some((position, intensity.max(0.)))
    }

    /// Add noise to the colours of a packed RGBA8 image in place.
    ///
    /// CUDA scales a channel to 0..=1, so `mean` and `stdev` are fractions, and
    /// `slope * channel + intercept` is a variance. The CPU code works on bytes:
    /// `mean` and `stdev` are in units of 1/255, `intercept` is a mean, and
    /// `slope` is the standard deviation of a white pixel. It falls in
    /// proportion to the mean of the three channels. Return `None` for invalid
    /// parameters or a wrong length, and leave the image unchanged.
    pub fn camera_noise(self, noise: CameraNoise, rgba: &mut [u8], seed: u32) -> Option<()> {
        if self == Self::Cuda {
            return noise.apply(rgba, seed);
        }
        image::pixels(rgba.len(), 4)?;
        let (mean, stdev, by_pixel) = match noise {
            CameraNoise::None => return Some(()),
            CameraNoise::Gaussian { mean, stdev } => (mean, stdev, false),
            CameraNoise::PixelDependent { slope, intercept } => (intercept, slope, true),
        };
        if !mean.is_finite() || !stdev.is_finite() || stdev < 0. {
            return None;
        }
        let mut random = Generator(seed);
        for pixel in rgba.as_chunks_mut::<4>().0 {
            let sum: u16 = pixel[..3].iter().map(|&v| u16::from(v)).sum();
            let scale = if by_pixel {
                (f32::from(sum) / 3.).max(1.) / 255.
            } else {
                1.
            };
            let stdev = stdev * scale;
            for channel in &mut pixel[..3] {
                let draw = random.gaussian() as f32;
                // The cast truncates and limits the value to 0..=255.
                *channel = (f32::from(*channel) + (draw * stdev + mean)) as u8;
            }
        }
        Some(())
    }

    /// Convert packed RGBA8 to gray. CUDA takes the mean of the three channels,
    /// truncated. The CPU code uses the weights 0.299, 0.587 and 0.114 of
    /// ITU-R BT.601 and rounds to the nearest byte.
    pub fn grayscale(self, rgba: &[u8]) -> Option<Vec<u8>> {
        if self == Self::Cuda {
            return image::grayscale(rgba);
        }
        image::pixels(rgba.len(), 4)?;
        let gray = |&[r, g, b, _]: &[u8; 4]| {
            let [r, g, b] = [r, g, b].map(f32::from);
            (0.299 * r + 0.587 * g + 0.114 * b + 0.5) as u8
        };
        Some(rgba.as_chunks::<4>().0.iter().map(gray).collect())
    }
}

// A return at the range zero has an intensity and stays, as in the kernels.
fn missing(hit: &mut Return, axis: Vec3) {
    if hit.range == 0. && hit.intensity == 0. {
        hit.range = FAR;
        hit.point = axis * FAR;
    }
}
