use crate::rays::Random;

/// `cameraPost` of the Metal back-end of Chrono::Sensor
/// (metal/shaders/ChMetalRTShaderMSL.h), the last step of its color camera,
/// with the settings of `ChMetalRTScene::SetExposure`, `SetVignette` and
/// `SetSensorNoise` and the gamma of the camera. In this order each color is
/// multiplied by [Self::exposure] and by the vignette
/// `max(0, 1 - vignette (x² + y²))`, with `x` and `y` from -1 to 1 across the
/// image, raised to the power `1 / gamma`, given Gaussian noise and limited to
/// 0 to 1.
///
/// This is a simple look for the whole scene. The lens and the sensor of a
/// physics-based camera ([crate::camera::PhysCamera]) follow other laws: a
/// vignette with the fourth power of the cosine of the field angle, and noise
/// that depends on the electrons of a pixel. The OptiX renderer has neither
/// the exposure nor the vignette of this function.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScenePost {
    /// Factor on the linear light, above 0; 1 changes nothing.
    pub exposure: f32,
    /// Share of the light that is lost at the middle of each edge, at least 0;
    /// a corner loses twice this share.
    pub vignette: f32,
    /// Above 0; 2.2 is close to sRGB, 1 keeps linear light. A value below 0.01
    /// acts as 0.01.
    pub gamma: f32,
    /// Standard deviation of the noise of each channel after the gamma, at
    /// least 0, in units of the full scale.
    pub noise: f32,
}

impl Default for ScenePost {
    /// The defaults of `ChMetalRTScene` and `ChCameraSensor`: the gamma alone.
    fn default() -> Self {
        Self {
            exposure: 1.,
            vignette: 0.,
            gamma: 2.2,
            noise: 0.,
        }
    }
}

impl ScenePost {
    /// Finite settings in the ranges of the fields.
    pub fn valid(&self) -> bool {
        let Self {
            exposure,
            vignette,
            gamma,
            noise,
        } = *self;
        [exposure, vignette, gamma, noise]
            .iter()
            .all(|v| v.is_finite())
            && exposure > 0.
            && vignette >= 0.
            && gamma > 0.
            && noise >= 0.
    }

    /// Change linear light into the image, in place. `rgba` holds `width`
    /// times `height` pixels of four values, rows from the bottom; the fourth
    /// value passes unchanged. `seed` is the seed of the camera for this frame
    /// (`ChSensorManager::GetDeterministicSeed`): the same seed gives the same
    /// noise. The renderer draws samples of area lights and of the lens from
    /// the same stream before this step; here the noise starts the stream.
    ///
    /// The arithmetic is the one of the shader in f32, in its order, with
    /// `pow`, `log` and `cos` in f64 rounded once. `None`, with the image
    /// unchanged, for invalid settings, another size, more than
    /// [crate::lidar::MAX_RAYS] pixels or a value that is not finite. No extra
    /// memory.
    pub fn apply(&self, width: usize, height: usize, rgba: &mut [f32], seed: u64) -> Option<()> {
        let count = width.checked_mul(height)?;
        let valid = self.valid()
            && (1..=crate::lidar::MAX_RAYS).contains(&count)
            && count.checked_mul(4) == Some(rgba.len())
            && rgba.iter().all(|v| v.is_finite());
        if !valid {
            return None;
        }
        // cameraRngKey: both halves of the seed in 32 bits.
        let key = seed as u32 ^ ((seed >> 32) as u32).wrapping_mul(0x9e37_79b9);
        let power = 1. / self.gamma.max(0.01);
        for (i, pixel) in rgba.as_chunks_mut::<4>().0.iter_mut().enumerate() {
            let across = |v: usize, n: usize| (v as f32 + 0.5) / n as f32 * 2. - 1.;
            let (x, y) = (across(i % width, width), across(i / width, height));
            let light = (1. - self.vignette * (x * x + y * y)).max(0.);
            let mut random =
                Random::from_state((i as u32).wrapping_mul(40503).wrapping_add(13) ^ key);
            for value in &mut pixel[..3] {
                let linear = *value * self.exposure;
                let linear = if self.vignette > 0. {
                    linear * light
                } else {
                    linear
                };
                // A large exposure overflows to the limit of the image.
                let mut out = f64::from(linear.max(0.)).powf(f64::from(power)) as f32;
                if self.noise > 0. {
                    out += normal(&mut random) * self.noise;
                }
                *value = out.clamp(0., 1.);
            }
        }
        Some(())
    }
}

// gaussf: a standard normal number of the Box-Muller transform, from two
// numbers of rndf, which gives multiples of 2^-32.
fn normal(random: &mut Random) -> f32 {
    let mut uniform = || random.bits() as f32 * (1. / 4_294_967_296.);
    let (u1, u2) = (uniform().max(1e-6), uniform());
    let radius = (-2. * f64::from(u1).ln() as f32).sqrt();
    radius * f64::from(std::f32::consts::TAU * u2).cos() as f32
}
