//! The optics and the electronics of a real camera, after `phys_cam_ops.cu`.
//!
//! Every function takes packed RGBA in f32 with the distance in metres in the
//! fourth channel, as [crate::rays::ColorCamera] gives it. The order of the C++
//! camera is defocus, vignette, exposure, noise and response. Lengths have the
//! unit metre. The functions return `None` for a wrong length of the image or
//! for a parameter that has no meaning.
use super::pixels;
use crate::noise::Generator;

/// The wavelengths of the red, green and blue channel (nm), `WAVELENGTH_RED`,
/// `WAVELENGTH_GREEN` and `WAVELENGTH_BLUE` of `phys_cam_ops.cu`.
pub const WAVELENGTHS: [f64; 3] = [700., 546.1, 435.8];

/// Gaussian blur of each pixel with the diameter of its circle of confusion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Defocus {
    pub focal_length: f32,
    pub focus_distance: f32,
    pub f_number: f32,
    pub pixel_size: f32,
    /// Correction of the diameter in pixels: `gain * diameter + bias`.
    pub gain: f32,
    pub bias: f32,
    /// When the correction shrinks a blurred pixel to the size 1, a blur of
    /// size 1 leaves the pixel as it is. `phys_cam_ops.cu:71-99` instead applies
    /// its one unnormalized Gaussian tap, which multiplies the color by
    /// `(6 / sqrt(2 pi))^2`, about 5.73. And the kernel uses
    /// `min(img_w, …)` and `min(img_h, …)` as inclusive bounds
    /// (phys_cam_ops.cu:82-87): a window at the right border also reads the
    /// column `img_w`, which is the first pixel of the next row in the buffer,
    /// and a window at the top border reads the row `img_h`, past the buffer.
    /// `true` gives both compiled results; a read past the buffer, whose value
    /// the GPU leaves undefined, counts as zero.
    pub compiled_quirks: bool,
}

impl Defocus {
    /// The odd size in pixels of the kernel at a distance, 0 or 1 for a sharp
    /// pixel. The background has the distance zero and stays sharp.
    pub fn kernel(&self, distance: f32) -> usize {
        let size = self.circle(distance);
        if size <= 1 {
            return size.max(0) as usize;
        }
        let size = ((self.gain * size as f32 + self.bias) as i32).max(1) as usize;
        size | 1
    }

    // The diameter in pixels of the circle of confusion, rounded up.
    fn circle(&self, distance: f32) -> i32 {
        if distance <= 1e-9 {
            return 0;
        }
        let (f, u) = (self.focal_length, self.focus_distance);
        let circle =
            f * f * (distance - u).abs() / (self.f_number * self.pixel_size * distance * (u - f));
        circle.ceil() as i32
    }

    /// The image ends the sums, see [Self::compiled_quirks] for the source.
    /// The weights keep the sum of the source, which is less than one at a
    /// border. The arithmetic is the one of the kernel in f32, in its order.
    pub fn apply(&self, rgbd: &[f32], width: usize, height: usize) -> Option<Vec<f32>> {
        let limit = width.max(height).min(1 << 12);
        let valid = self.focal_length > 0.
            && self.focus_distance > self.focal_length
            && self.f_number > 0.
            && self.pixel_size > 0.
            && self.gain.is_finite()
            && self.bias.is_finite();
        if !valid || pixels(rgbd.len(), 4)? != width.checked_mul(height)? {
            return None;
        }
        let source = rgbd.as_chunks::<4>().0;
        let mut out = Vec::with_capacity(rgbd.len());
        for (i, &[r, g, b, distance]) in source.iter().enumerate() {
            let size = self.kernel(distance);
            // A size of 1 after the correction of a blurred pixel.
            let shrunk = size == 1 && self.compiled_quirks && self.circle(distance) > 1;
            if size <= 1 && !shrunk {
                out.extend([r, g, b, 1.]);
                continue;
            }
            // Gaussian1D of phys_cam_ops.cu:42-46.
            let sigma = size as f32 / 6.;
            let coefficient = 1. / ((std::f64::consts::TAU as f32).sqrt() * sigma);
            let weight = |k: usize| {
                let k = k as f32;
                coefficient * once(f64::exp, -(k * k) / (2. * sigma * sigma))
            };
            let half = (size / 2).min(limit);
            let (x, y) = (i % width, i / width);
            // The last row and column of the window, inclusive.
            let (last_row, last_column) = if self.compiled_quirks {
                ((y + half).min(height), (x + half).min(width))
            } else {
                ((y + half).min(height - 1), (x + half).min(width - 1))
            };
            let mut sum = [0_f32; 3];
            for row in y.saturating_sub(half)..=last_row {
                let wy = weight(row.abs_diff(y));
                for column in x.saturating_sub(half)..=last_column {
                    let wx = weight(column.abs_diff(x));
                    let pixel = source.get(row * width + column).copied();
                    for (total, value) in sum.iter_mut().zip(pixel.unwrap_or_default()) {
                        *total += value * wy * wx;
                    }
                }
            }
            out.extend([sum[0], sum[1], sum[2], 1.]);
        }
        Some(out)
    }
}

/// Natural vignetting: the light falls with the fourth power of the cosine of
/// the field angle. `gain` is the share of this effect, from 0 to 1. The
/// arithmetic is the one of `cuda_phys_cam_vignetting_kernel` in its order,
/// with `pow(cosf(atanf(r / f)), 4)` in f64 as the host evaluates `pow`.
pub fn vignette(
    rgbd: &mut [f32],
    width: usize,
    height: usize,
    focal_length: f32,
    sensor_width: f32,
    gain: f32,
) -> Option<()> {
    let valid = focal_length > 0. && sensor_width > 0. && gain.is_finite();
    if !valid || pixels(rgbd.len(), 4)? != width.checked_mul(height)? {
        return None;
    }
    let (w, h) = (width as f32, height as f32);
    for (i, pixel) in rgbd.as_chunks_mut::<4>().0.iter_mut().enumerate() {
        let x = ((i % width) as f32 - (w - 1.) / 2.) / w * sensor_width;
        let y = ((i / width) as f32 - (h - 1.) / 2.) / w * sensor_width;
        let angle = once(f64::atan, (x * x + y * y).sqrt() / focal_length);
        let cosine = once(f64::cos, angle);
        let factor = f64::from(1. - gain) + f64::from(gain) * f64::from(cosine).powf(4.);
        scale(pixel, [factor as f32; 3]);
    }
    Some(())
}

/// A single-precision function as its f64 form rounded once. The last place of
/// `atanf`, `cosf`, `expf` and `log2f` depends on the math library and its
/// version, and the fourth power of a small cosine makes that place visible.
fn once(function: fn(f64) -> f64, x: f32) -> f32 {
    function(f64::from(x)) as f32
}

fn scale(pixel: &mut [f32; 4], factors: [f32; 3]) {
    for (value, factor) in pixel.iter_mut().zip(factors) {
        *value *= factor;
    }
}

/// The light on a pixel during an exposure, in electrons.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Exposure {
    pub f_number: f32,
    /// Seconds.
    pub time: f32,
    pub pixel_size: f32,
    /// Light of a pixel with the value 1.
    pub light: f32,
    /// Quantum efficiency of the red, green and blue channel.
    pub efficiencies: [f32; 3],
    pub gain: f32,
}

impl Exposure {
    pub fn apply(&self, rgbd: &mut [f32]) -> Option<()> {
        pixels(rgbd.len(), 4)?;
        // G P / N / N C C t QE in the order of phys_cam_ops.cu:180.
        let (n, c) = (self.f_number, self.pixel_size);
        let factors =
            (self.efficiencies).map(|e| self.gain * self.light / n / n * c * c * self.time * e);
        if self.f_number <= 0. || !factors.iter().all(|v| v.is_finite()) {
            return None;
        }
        for pixel in rgbd.as_chunks_mut::<4>().0 {
            scale(pixel, factors);
        }
        Some(())
    }
}

/// Dark current, shot noise and read noise of the three channels, in electrons.
/// A normal distribution takes the place of the Poisson distribution. Each
/// normal draw is rounded to f32 and multiplied by its gain in f32, as
/// `curand_normal` and the kernel do; the count of electrons is f64.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Electrons {
    pub time: f32,
    pub dark_currents: [f32; 3],
    pub gains: [f32; 3],
    pub read_noise: [f32; 3],
    /// The shot noise has the standard deviation `gain * sqrt(count)`. A
    /// negative count (a negative input) has no shot noise here.
    /// `cuda_phys_cam_noise_kernel` takes `sqrt` of the negative count
    /// (phys_cam_ops.cu:228) and gives NaN; `true` gives that result.
    pub compiled_quirks: bool,
}

impl Electrons {
    pub fn apply(&self, rgbd: &mut [f32], seed: u32) -> Option<()> {
        pixels(rgbd.len(), 4)?;
        let positive = |v: &f32| *v >= 0. && v.is_finite();
        let parameters = [self.dark_currents, self.gains, self.read_noise];
        if !positive(&self.time) || !parameters.as_flattened().iter().all(positive) {
            return None;
        }
        let mut random = Generator(seed);
        for pixel in rgbd.as_chunks_mut::<4>().0 {
            for (c, value) in pixel[..3].iter_mut().enumerate() {
                let mean = f64::from(*value) + f64::from(self.dark_currents[c] * self.time);
                let count = if self.compiled_quirks {
                    mean
                } else {
                    mean.max(0.)
                };
                let shot = f64::from(random.gaussian() as f32 * self.gains[c]) * count.sqrt();
                let read = f64::from(random.gaussian() as f32 * self.read_noise[c]);
                *value = (mean + shot + read) as f32;
            }
        }
        Some(())
    }
}

/// The curve from electrons to a digital value, usually from 0 to 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Curve {
    /// `gain * log2(iso * electrons)^gamma + bias`
    Gamma(f32),
    /// `1 / (1 + exp(-(gain * iso * electrons + bias)))`
    Sigmoid,
    /// `gain * iso * electrons + bias`
    Linear,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Response {
    pub curve: Curve,
    pub iso: f32,
    pub gains: [f32; 3],
    pub biases: [f32; 3],
}

impl Response {
    /// The logarithm of the gamma curve has no value for a dark pixel. The
    /// result is then not finite, as in the source. The sigmoid curve sets the
    /// fourth channel to 1, as `cuda_phys_cam_expsr2dv_kernel_sigmoid` does.
    pub fn apply(&self, rgbd: &mut [f32]) -> Option<()> {
        pixels(rgbd.len(), 4)?;
        let parameters = [self.gains, self.biases];
        if !self.iso.is_finite() || !parameters.as_flattened().iter().all(|v| v.is_finite()) {
            return None;
        }
        for pixel in rgbd.as_chunks_mut::<4>().0 {
            // The sigmoid kernel sets the fourth channel to 1, the two others keep it.
            if self.curve == Curve::Sigmoid {
                pixel[3] = 1.;
            }
            for (c, value) in pixel[..3].iter_mut().enumerate() {
                let (gain, bias) = (self.gains[c], self.biases[c]);
                *value = match self.curve {
                    Curve::Gamma(gamma) => {
                        let level = f64::from(once(f64::log2, self.iso * *value));
                        gain * level.powf(f64::from(gamma)) as f32 + bias
                    }
                    Curve::Sigmoid => {
                        1. / (1. + once(f64::exp, -(gain * self.iso * *value + bias)))
                    }
                    Curve::Linear => gain * self.iso * *value + bias,
                };
            }
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // A pixel 1 m in front of a lens focused at 3 m has a circle of about 21
    // pixels, and the gain 0.01 shrinks it to 1.
    #[test]
    fn a_blur_shrunk_to_one_pixel_copies_it_or_applies_the_compiled_tap() {
        let mut blur = Defocus {
            focal_length: 0.012,
            focus_distance: 3.,
            f_number: 1.6,
            pixel_size: 5.86e-6,
            gain: 0.01,
            bias: 0.,
            compiled_quirks: false,
        };
        assert!(blur.circle(1.) > 1);
        assert_eq!(blur.kernel(1.), 1);
        let image = [0.25, 0.5, 1., 1.];
        assert_eq!(blur.apply(&image, 1, 1).unwrap(), image);
        blur.compiled_quirks = true;
        let tap = 36. / std::f32::consts::TAU;
        let out = blur.apply(&image, 1, 1).unwrap();
        for c in 0..3 {
            assert!((out[c] - tap * image[c]).abs() < 1e-5, "{out:?}");
        }
        assert_eq!(out[3], 1.);
        // A sharp pixel stays a copy.
        assert_eq!(
            blur.apply(&[0.25, 0.5, 1., 0.], 1, 1).unwrap(),
            [0.25, 0.5, 1., 1.]
        );
    }

    #[test]
    fn only_the_sigmoid_sets_the_fourth_channel() {
        for (curve, alpha) in [
            (Curve::Sigmoid, 1.),
            (Curve::Linear, 7.),
            (Curve::Gamma(1.), 7.),
        ] {
            let mut image = [2., 2., 2., 7.];
            let response = Response {
                curve,
                iso: 1.,
                gains: [1.; 3],
                biases: [0.; 3],
            };
            response.apply(&mut image).unwrap();
            assert_eq!(image[3], alpha);
        }
    }
}
