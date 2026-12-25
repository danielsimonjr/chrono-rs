//! RGBA8 noise filters following `chrono_sensor/cuda/camera_noise.cu`.
use crate::noise::Generator;

/// Independent noise on RGB channels scaled to the interval 0..=1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CameraNoise {
    /// `NONE`: the image stays as it is.
    None,
    /// Constant mean and nonnegative standard deviation.
    Gaussian { mean: f32, stdev: f32 },
    /// Zero mean, with variance `slope * channel + intercept`.
    /// Both variance components must be nonnegative.
    PixelDependent { slope: f32, intercept: f32 },
}

impl CameraNoise {
    /// Apply noise to a packed RGBA8 frame in place, preserving every alpha byte.
    /// Invalid parameters or frame lengths return `None` before any writes.
    ///
    /// Each call starts a portable Box–Muller stream from `seed` in RGB order.
    /// There is no persistent GPU state, and the draws differ from cuRAND.
    /// Use a new seed per frame to vary the noise pattern.
    pub fn apply(self, rgba: &mut [u8], seed: u32) -> Option<()> {
        super::pixels(rgba.len(), 4)?;
        let identity = match self {
            Self::None => true,
            Self::Gaussian { mean, stdev } => {
                if !mean.is_finite() || !stdev.is_finite() || stdev < 0. {
                    return None;
                }
                mean == 0. && stdev == 0.
            }
            Self::PixelDependent { slope, intercept } => {
                // Validate the largest possible variance before sampling.
                if slope < 0. || intercept < 0. || !(slope + intercept).is_finite() {
                    return None;
                }
                slope == 0. && intercept == 0.
            }
        };
        if identity {
            return Some(());
        }

        let mut rng = Generator(seed);
        for pixel in rgba.as_chunks_mut::<4>().0 {
            for channel in &mut pixel[..3] {
                // A zero-variance channel still occupies its place in the stream.
                let draw = rng.gaussian() as f32;
                let noisy = match self {
                    Self::None => f32::from(*channel) / 255.,
                    Self::Gaussian { mean, stdev } => {
                        let noise = draw * stdev + mean;
                        // The constant-noise kernel uses a double denominator.
                        (f64::from(*channel) / 255. + f64::from(noise)) as f32
                    }
                    Self::PixelDependent { slope, intercept } => {
                        let x = f32::from(*channel) / 255.;
                        x + draw * (x * slope + intercept).sqrt()
                    }
                };
                *channel = (f64::from(noisy.clamp(0., 1.)) * 255.999) as u8;
            }
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::CameraNoise::{Gaussian, PixelDependent};

    #[test]
    fn seeded_draws_follow_rgb_order_and_preserve_alpha() {
        let input = [0, 96, 128, 0, 88, 224, 255, 73];
        for (model, expected) in [
            (
                Gaussian {
                    mean: 0.0625,
                    stdev: 0.125,
                },
                [0, 62, 173, 0, 97, 252, 248, 73],
            ),
            (
                PixelDependent {
                    slope: 0.04,
                    intercept: 0.,
                },
                [0, 47, 161, 0, 82, 241, 219, 73],
            ),
        ] {
            let sample = |seed| {
                let mut frame = input;
                model.apply(&mut frame, seed).unwrap();
                assert_eq!([frame[3], frame[7]], [0, 73]);
                frame
            };
            assert_eq!(sample(42), expected);
            assert_ne!(sample(43), expected);
            assert_eq!(sample(42), expected);
        }
    }

    #[test]
    fn zero_variance_preserves_all_levels_or_applies_a_clipped_bias() {
        let input: Vec<u8> = (0..=255).flat_map(|v| [v, 255 - v, v, v]).collect();
        for model in [
            Gaussian {
                mean: 0.,
                stdev: 0.,
            },
            PixelDependent {
                slope: 0.,
                intercept: 0.,
            },
        ] {
            let mut frame = input.clone();
            model.apply(&mut frame, 0).unwrap();
            assert_eq!(frame, input);
        }
        for (mean, expected) in [
            (0.5, [127, 129, 255, 17]),
            (-1., [0, 0, 0, 17]),
            (1., [255, 255, 255, 17]),
        ] {
            let mut frame = [0, 1, 255, 17];
            Gaussian { mean, stdev: 0. }.apply(&mut frame, 1).unwrap();
            assert_eq!(frame, expected);
        }
    }

    #[test]
    fn channel_means_and_variances_follow_each_model() {
        let input = [64, 128, 192, 255];
        let count = 16_384;
        for (model, mean, slope, intercept) in [
            (
                Gaussian {
                    mean: 0.015625,
                    stdev: 0.03125,
                },
                0.015625,
                0.,
                0.03125 * 0.03125,
            ),
            (
                PixelDependent {
                    slope: 0.0018,
                    intercept: 0.0004,
                },
                0.,
                0.0018,
                0.0004,
            ),
        ] {
            let mut frame = input.repeat(count);
            model.apply(&mut frame, 2025).unwrap();
            for (i, &level) in input[..3].iter().enumerate() {
                let mut sum = 0.;
                let mut sum2 = 0.;
                for pixel in frame.as_chunks::<4>().0 {
                    let error = (f64::from(pixel[i]) - f64::from(level)) / 255.;
                    sum += error;
                    sum2 += error * error;
                }
                let average = sum / count as f64;
                let variance = sum2 / count as f64 - average * average;
                let expected = slope * f64::from(level) / 255. + intercept;
                // Allow for 8-bit quantization and finite sample size.
                assert!((average - mean).abs() < 0.0025);
                assert!((variance / expected - 1.).abs() < 0.05);
            }
        }
    }

    #[test]
    fn invalid_parameters_and_incomplete_frames_are_atomic() {
        let input = [12, 123, 34, 45, 222, 34, 122, 18];
        for invalid in [-1., f32::NAN, f32::INFINITY] {
            for model in [
                Gaussian {
                    mean: 0.,
                    stdev: invalid,
                },
                PixelDependent {
                    slope: invalid,
                    intercept: 1.,
                },
                PixelDependent {
                    slope: 1.,
                    intercept: invalid,
                },
            ] {
                let mut frame = input;
                assert!(model.apply(&mut frame, 1).is_none());
                assert_eq!(frame, input);
            }
        }
        for model in [
            Gaussian {
                mean: f32::NAN,
                stdev: 0.1,
            },
            PixelDependent {
                slope: f32::MAX,
                intercept: f32::MAX,
            },
        ] {
            let mut frame = input;
            assert!(model.apply(&mut frame, 1).is_none());
            assert_eq!(frame, input);
        }
        let model = Gaussian {
            mean: 0.,
            stdev: 0.1,
        };
        for len in [0, 3, 5, 7] {
            let mut frame = input;
            assert!(model.apply(&mut frame[..len], 1).is_none());
            assert_eq!(frame, input);
        }
    }
}
