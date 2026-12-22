//! The optics and the electronics of a real camera, after `phys_cam_ops.cu`.
//!
//! Every function takes packed RGBA in f32 with the distance in metres in the
//! fourth channel, as [crate::rays::ColorCamera] gives it. The order of the C++
//! camera is defocus, vignette, exposure, noise and response. Lengths have the
//! unit metre. The functions return `None` for a wrong length of the image or
//! for a parameter that has no meaning.
use super::pixels;
use crate::noise::Generator;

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
    /// `(6 / sqrt(2 pi))^2`, about 5.73. `true` gives that compiled result.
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

    /// The source also reads one column and one row after the image, which
    /// holds the start of the next row. Here the image ends the sums. The
    /// weights keep the sum of the source, which is less than one at a border.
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
            let sigma = size as f32 / 6.;
            let weight = |k: usize| {
                let k = k as f32;
                (-k * k / (2. * sigma * sigma)).exp() / ((std::f32::consts::TAU).sqrt() * sigma)
            };
            let half = (size / 2).min(limit);
            let (x, y) = (i % width, i / width);
            let mut sum = [0_f32; 3];
            for row in y.saturating_sub(half)..=(y + half).min(height - 1) {
                for column in x.saturating_sub(half)..=(x + half).min(width - 1) {
                    let w = weight(row.abs_diff(y)) * weight(column.abs_diff(x));
                    let pixel = source[row * width + column];
                    for (total, value) in sum.iter_mut().zip(pixel) {
                        *total += value * w;
                    }
                }
            }
            out.extend([sum[0], sum[1], sum[2], 1.]);
        }
        Some(out)
    }
}

/// Natural vignetting: the light falls with the fourth power of the cosine of
/// the field angle. `gain` is the share of this effect, from 0 to 1.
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
    let pitch = sensor_width / width as f32;
    for (i, pixel) in rgbd.as_chunks_mut::<4>().0.iter_mut().enumerate() {
        let x = ((i % width) as f32 - (width - 1) as f32 / 2.) * pitch;
        let y = ((i / width) as f32 - (height - 1) as f32 / 2.) * pitch;
        // cos(atan(r / f))² = 1 / (1 + (r / f)²)
        let square = 1. / (1. + (x * x + y * y) / (focal_length * focal_length));
        scale(pixel, [1. - gain + gain * square * square; 3]);
    }
    Some(())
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
        let area = self.pixel_size * self.pixel_size;
        let common = self.gain * self.light / (self.f_number * self.f_number) * area * self.time;
        let factors = self.efficiencies.map(|e| common * e);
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
/// A normal distribution takes the place of the Poisson distribution.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Electrons {
    pub time: f32,
    pub dark_currents: [f32; 3],
    pub gains: [f32; 3],
    pub read_noise: [f32; 3],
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
                let shot = random.gaussian() * f64::from(self.gains[c]) * mean.max(0.).sqrt();
                let read = random.gaussian() * f64::from(self.read_noise[c]);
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
                    Curve::Gamma(gamma) => gain * (self.iso * *value).log2().powf(gamma) + bias,
                    Curve::Sigmoid => 1. / (1. + (-(gain * self.iso * *value + bias)).exp()),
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
