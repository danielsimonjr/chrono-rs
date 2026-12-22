//! ChFilterCameraExposureCorrect: the exposure of an RGBA8 image moves toward a
//! target from the mean of each channel, after `exposure_correct_kernel_1` and
//! `exposure_correct_kernel_2` of `image_ops.cu`, in f32 as the kernels.
use super::pixels;

/// The coefficients of ChFilterCameraExposureCorrect. A channel value `p` in
/// [0, 1] has the exposure `e = ln(p / (1 - p))`, which becomes
/// `(a + a1 m) e + (b + b1 m)` with the mean `m` of the exposures of the
/// channel, `a = a0 log2(1000 t) + a2` and `b = b0 log2(1000 t) + b2` for the
/// exposure time `t` in seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExposureCorrect {
    pub a0: f32,
    pub a1: f32,
    pub a2: f32,
    pub b0: f32,
    pub b1: f32,
    pub b2: f32,
    pub time: f32,
    /// The mean of a channel takes only values strictly between 0.001 and
    /// 0.999. Without such a value the channel keeps its bytes. The kernel then
    /// divides zero by zero, and the minimum and maximum of CUDA turn the NaN
    /// into 1, so the channel becomes 255 (`image_ops.cu:381-396`). A gain
    /// `a + a1 m` of zero makes every byte the sigmoid of the offset, while the
    /// kernel multiplies the infinite exposure of a byte 0 or 255 by zero and
    /// writes 255 for the NaN (`image_ops.cu:398-408`). `true` gives these
    /// compiled results.
    pub compiled_quirks: bool,
}

impl ExposureCorrect {
    /// The gain `a` and the offset `b` of ChFilterCameraExposureCorrect::Initialize.
    pub fn coefficients(&self) -> (f32, f32) {
        let l = (self.time * 1000.).log2();
        (self.a0 * l + self.a2, self.b0 * l + self.b2)
    }

    /// Correct the RGB channels of packed RGBA8 bytes in place; alpha stays.
    /// Returns `None` for an empty or partial image, or a coefficient or time
    /// that is not finite, with the image unchanged.
    pub fn apply(&self, rgba: &mut [u8]) -> Option<()> {
        let count = pixels(rgba.len(), 4)?;
        let values = [
            self.a0, self.a1, self.a2, self.b0, self.b1, self.b2, self.time,
        ];
        let (a, b) = self.coefficients();
        if !values.iter().all(|v| v.is_finite()) || !a.is_finite() || !b.is_finite() {
            return None;
        }
        let exposure = |byte: u8| {
            let p = f64::from(f32::from(byte) / 255.);
            ((p / (1. - p)) as f32).ln()
        };
        // Kernel 1: the sum of exposure / pixel count of the values inside the
        // open interval, in f32 and in pixel order.
        let mut sums = [0_f32; 3];
        let mut counts = [0_i32; 3];
        for pixel in rgba.as_chunks::<4>().0 {
            for c in 0..3 {
                let p = f64::from(f32::from(pixel[c]) / 255.);
                if 0.001 < p && p < 0.999 {
                    sums[c] += exposure(pixel[c]) / count as f32;
                    counts[c] += 1;
                }
            }
        }
        for pixel in rgba.as_chunks_mut::<4>().0 {
            for c in 0..3 {
                if counts[c] == 0 {
                    if self.compiled_quirks {
                        pixel[c] = 255;
                    }
                    continue;
                }
                let mean = sums[c] * count as f32 / counts[c] as f32;
                let gain = a + self.a1 * mean;
                // A gain of zero leaves only the offset. The kernel multiplies
                // the infinite exposure of a byte 0 or 255 by it, which gives NaN.
                let e = if gain == 0. && !self.compiled_quirks {
                    b + self.b1 * mean
                } else {
                    gain * exposure(pixel[c]) + (b + self.b1 * mean)
                };
                // The kernel divides in f64 and rounds once to f32. CUDA clamps
                // with fminf and fmaxf, which take 1 for a NaN.
                let p = (1. / (1. + f64::from((-e).exp()))) as f32;
                let p = if p.is_nan() { 1. } else { p.clamp(0., 1.) };
                pixel[c] = (f64::from(p) * 255.999) as u8;
            }
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn filter() -> ExposureCorrect {
        ExposureCorrect {
            a0: 0.1,
            a1: -0.2,
            a2: 0.9,
            b0: 0.05,
            b1: -0.3,
            b2: 0.1,
            time: 0.032,
            compiled_quirks: false,
        }
    }

    #[test]
    fn the_identity_keeps_every_byte() {
        let identity = ExposureCorrect {
            a0: 0.,
            a1: 0.,
            a2: 1.,
            b0: 0.,
            b1: 0.,
            b2: 0.,
            ..filter()
        };
        let image: Vec<u8> = (0..=255).flat_map(|v| [v, 255 - v, v / 2, 7]).collect();
        let mut out = image.clone();
        identity.apply(&mut out).unwrap();
        assert_eq!(out, image);
    }

    #[test]
    fn a_channel_without_mean_stays_or_saturates_when_compiled() {
        let image = [0, 128, 255, 9, 255, 64, 0, 9];
        let mut out = image;
        filter().apply(&mut out).unwrap();
        assert_eq!((out[0], out[4], out[3], out[7]), (0, 255, 9, 9));
        assert_ne!(out[1], 128);
        let mut compiled = image;
        ExposureCorrect {
            compiled_quirks: true,
            ..filter()
        }
        .apply(&mut compiled)
        .unwrap();
        assert_eq!((compiled[0], compiled[4]), (255, 255));
        assert_eq!(compiled[1..3], out[1..3]);
    }

    // With the gain zero, the kernel multiplies the exposure -inf of a black
    // byte and +inf of a white byte by zero. The NaN then becomes 1 in the
    // fminf and fmaxf of CUDA (image_ops.cu:398-408), so these bytes become
    // 255 with the compiled quirks. The documented formula with the gain zero
    // gives every byte the sigmoid of the offset, here 0.5.
    #[test]
    fn a_gain_of_zero_gives_the_sigmoid_of_the_offset() {
        let zero = ExposureCorrect {
            a0: 0.,
            a1: 0.,
            a2: 0.,
            b0: 0.,
            b1: 0.,
            b2: 0.,
            ..filter()
        };
        // The blue channel has no mean and keeps its bytes.
        for (compiled_quirks, expected) in [
            (false, [127, 127, 255, 3, 127, 127, 255, 4]),
            (true, [255, 127, 255, 3, 127, 255, 255, 4]),
        ] {
            let mut image = [0, 100, 255, 3, 100, 0, 255, 4];
            ExposureCorrect {
                compiled_quirks,
                ..zero
            }
            .apply(&mut image)
            .unwrap();
            assert_eq!(image, expected, "{compiled_quirks}");
        }
    }

    #[test]
    fn invalid_input_leaves_the_image() {
        let image = [10, 20, 30, 40];
        for f in [
            ExposureCorrect {
                time: 0.,
                ..filter()
            },
            ExposureCorrect {
                a1: f32::NAN,
                ..filter()
            },
        ] {
            let mut out = image;
            assert!(f.apply(&mut out).is_none());
            assert_eq!(out, image);
        }
        assert!(filter().apply(&mut []).is_none());
        assert!(filter().apply(&mut [1, 2, 3]).is_none());
    }
}
