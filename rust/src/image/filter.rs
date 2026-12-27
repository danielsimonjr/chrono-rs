//! CPU equivalents of the spatial filters in chrono_sensor/cuda/image_ops.cu.

use super::pixels;

fn sampled_len(
    len: usize,
    width: usize,
    height: usize,
    channels: usize,
    factor: usize,
) -> Option<usize> {
    if !(1..=4).contains(&channels)
        || width.checked_mul(height)? != pixels(len, channels)?
        || factor == 0
        || !width.is_multiple_of(factor)
        || !height.is_multiple_of(factor)
    {
        return None;
    }
    Some(len / factor / factor)
}

/// Average RGB over each factor-sized square and its one-pixel reflected border.
/// Like image_alias_kernel, even factor 1 smooths a 3x3 neighborhood. The
/// floating-point means truncate to bytes and output alpha is always opaque.
pub fn downsample_rgba(rgba: &[u8], width: usize, height: usize, factor: usize) -> Option<Vec<u8>> {
    smoothed::<4>(rgba, width, height, factor)
}

/// [downsample_rgba] for a gray image of one byte per pixel (the R8 buffer of ChFilterImageResize).
pub fn downsample_gray(gray: &[u8], width: usize, height: usize, factor: usize) -> Option<Vec<u8>> {
    smoothed::<1>(gray, width, height, factor)
}

fn smoothed<const C: usize>(
    pixels: &[u8],
    width: usize,
    height: usize,
    factor: usize,
) -> Option<Vec<u8>> {
    let mut out = Vec::new();
    out.try_reserve_exact(sampled_len(pixels.len(), width, height, C, factor)?)
        .ok()?;
    let side = factor + 2;
    for y in (0..height).step_by(factor) {
        for x in (0..width).step_by(factor) {
            let mut sum = [0f32; C];
            // The halo reaches at most one pixel beyond each edge. Reflection
            // repeats the edge pixel on both sides, including singletons.
            for i in y..y + side {
                let row = i.saturating_sub(1).min(height - 1) * width;
                for j in x..x + side {
                    let base = C * (row + j.saturating_sub(1).min(width - 1));
                    for (c, value) in sum.iter_mut().enumerate() {
                        *value += f32::from(pixels[base + c]);
                    }
                }
            }
            let mean = sum.iter().map(|s| (s / (side * side) as f32) as u8);
            out.extend(mean.enumerate().map(|(c, v)| if c == 3 { 255 } else { v }));
        }
    }
    Some(out)
}

/// Average disjoint squares of interleaved float pixels (one to four channels).
/// All channels participate, including the fourth. Accumulation follows
/// image_alias_float_kernel in row-major f32 order. Reject nonfinite sums.
pub fn downsample_f32(
    values: &[f32],
    width: usize,
    height: usize,
    channels: usize,
    factor: usize,
) -> Option<Vec<f32>> {
    let mut out = Vec::new();
    out.try_reserve_exact(sampled_len(values.len(), width, height, channels, factor)?)
        .ok()?;
    for y in (0..height).step_by(factor) {
        for x in (0..width).step_by(factor) {
            let mut sum = [0f32; 4];
            for i in y..y + factor {
                for j in x..x + factor {
                    let base = (i * width + j) * channels;
                    for (c, value) in sum[..channels].iter_mut().enumerate() {
                        *value += values[base + c];
                    }
                }
            }
            for &s in &sum[..channels] {
                if !s.is_finite() {
                    return None;
                }
                out.push(s / (factor * factor) as f32);
            }
        }
    }
    Some(out)
}

/// Average disjoint squares of interleaved 16-bit pixels (one to four
/// channels) with the truncated integer mean of image_alias_rgba16_kernel. The
/// sum has 64 bits. With `compiled_quirks` it has 32 bits, as in the kernel
/// (image_ops.cu:580), and wraps around for a bright square above the factor 256.
pub fn downsample_u16(
    values: &[u16],
    width: usize,
    height: usize,
    channels: usize,
    factor: usize,
    compiled_quirks: bool,
) -> Option<Vec<u16>> {
    let length = sampled_len(values.len(), width, height, channels, factor)?;
    let mut out = Vec::new();
    out.try_reserve_exact(length).ok()?;
    for y in (0..height).step_by(factor) {
        for x in (0..width).step_by(factor) {
            for c in 0..channels {
                let mut sum = 0u64;
                for i in y..y + factor {
                    for j in x..x + factor {
                        sum += u64::from(values[(i * width + j) * channels + c]);
                    }
                }
                if compiled_quirks {
                    sum = u64::from(sum as u32);
                }
                out.push((sum / (factor * factor) as u64) as u16);
            }
        }
    }
    Some(out)
}

// Gaussian kernels use abs(i) at the low edge and 2*n-i-1 at the high
// edge. Repeat those reflections when the kernel is wider than the image.
fn reflected(i: usize, radius: usize, n: usize) -> usize {
    let period = 2 * n - 1;
    let folded = i.abs_diff(radius) % period;
    folded.min(period - folded)
}

/// Separable Gaussian blur of all four channels, with sigma = factor / 4.
/// A factor in 1..=16 bounds each pass to 25 samples per pixel. The CUDA
/// kernels race on in-place writes. Here each horizontal pass reads a complete
/// vertically filtered row. We normalize the discrete weights to preserve
/// constant images, and round to the nearest byte only at the end.
pub fn gaussian_rgba(rgba: &[u8], width: usize, height: usize, factor: usize) -> Option<Vec<u8>> {
    if !(1..=16).contains(&factor) || width.checked_mul(height)? != pixels(rgba.len(), 4)? {
        return None;
    }
    let mut out = Vec::new();
    out.try_reserve_exact(rgba.len()).ok()?;
    // The source uses floor(3.14 * sigma) for its truncation radius.
    let radius = 314 * factor / 400;
    if radius == 0 {
        out.extend_from_slice(rgba);
        return Some(out);
    }
    let sigma = factor as f64 / 4.;
    let mut weights: Vec<_> = (0..=2 * radius)
        .map(|k| {
            let t = k.abs_diff(radius) as f64 / sigma;
            (-0.5 * t * t).exp()
        })
        .collect();
    let total: f64 = weights.iter().sum();
    for weight in &mut weights {
        *weight /= total;
    }

    let mut row = Vec::new();
    row.try_reserve_exact(width).ok()?;
    row.resize(width, [0f64; 4]);
    for y in 0..height {
        row.fill([0.; 4]);
        for (k, &weight) in weights.iter().enumerate() {
            let start = 4 * width * reflected(y + k, radius, height);
            let src = &rgba[start..start + 4 * width];
            for (acc, pixel) in row.iter_mut().zip(src.as_chunks::<4>().0) {
                for (channel, &sample) in acc.iter_mut().zip(pixel) {
                    *channel += weight * f64::from(sample);
                }
            }
        }
        for x in 0..width {
            let mut pixel = [0f64; 4];
            for (k, &weight) in weights.iter().enumerate() {
                let sample = row[reflected(x + k, radius, width)];
                for (value, channel) in pixel.iter_mut().zip(sample) {
                    *value += weight * channel;
                }
            }
            out.extend(pixel.map(|s| s.round() as u8));
        }
    }
    Some(out)
}

/// The blur as image_gauss_kernel_vert and image_gauss_kernel_horiz of
/// image_ops.cu compile it, with the threads in index order. Three things
/// differ from [gaussian_rgba]: a sample above or left of the pixel is
/// already blurred, because the kernels write to their own input; the weights
/// do not add up to one, so each pass with the factor 1 multiplies the image by 1.596; and
/// both passes truncate to bytes. The kernels read outside of an image that is
/// not wider and higher than their radius, 0.785 times the factor; such an
/// image is rejected.
#[allow(clippy::approx_constant)]
pub fn gaussian_rgba_in_place(
    rgba: &[u8],
    width: usize,
    height: usize,
    factor: usize,
) -> Option<Vec<u8>> {
    if !(1..=16).contains(&factor) || width.checked_mul(height)? != pixels(rgba.len(), 4)? {
        return None;
    }
    let sigma = factor as f32 / 4.;
    let radius = (3.14 * sigma) as usize;
    if radius >= width.min(height) {
        return None;
    }
    let weights: Vec<f32> = (0..=2 * radius)
        .map(|k| {
            let offset = k as f32 - radius as f32;
            (-offset * offset / (2. * sigma * sigma)).exp() / (2f32 * 3.14 * sigma * sigma).sqrt()
        })
        .collect();
    let mut out = Vec::new();
    out.try_reserve_exact(rgba.len()).ok()?;
    out.extend_from_slice(rgba);
    let row_bytes = 4 * width;
    for (step, n) in [(row_bytes, height), (4, width)] {
        for index in 0..out.len() {
            let i = index / step % n;
            let first = index - i * step;
            let sum: f32 = weights
                .iter()
                .enumerate()
                .map(|(k, weight)| {
                    weight * f32::from(out[first + reflected(i + k, radius, n) * step])
                })
                .sum();
            out[index] = sum as u8;
        }
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn byte_halo_repeats_edges_and_ignores_input_alpha() {
        let pair = [0, 90, 19, 0, 255, 0, 0, 23];
        assert_eq!(
            downsample_rgba(&pair, 2, 1, 1).unwrap(),
            [85, 60, 12, 255, 170, 30, 6, 255]
        );
        assert_eq!(
            downsample_rgba(&pair, 1, 2, 1).unwrap(),
            [85, 60, 12, 255, 170, 30, 6, 255]
        );
        assert_eq!(
            downsample_rgba(&pair[..4], 1, 1, 1).unwrap(),
            [0, 90, 19, 255]
        );
        // The two windows cover columns [0,0,1,2] and [1,2,3,3].
        let row = [0, 0, 0, 1, 40, 20, 12, 2, 80, 20, 12, 3, 240, 0, 0, 4];
        assert_eq!(
            downsample_rgba(&row.repeat(2), 4, 2, 2).unwrap(),
            [30, 10, 6, 255, 150, 10, 6, 255]
        );
    }

    #[test]
    fn float_blocks_preserve_channel_order_and_average_alpha() {
        let values = [
            0., 4., 8., 12., 1., 5., 9., 13., 2., 6., 10., 14., 3., 7., 11., 15.,
        ];
        assert_eq!(
            downsample_f32(&values, 2, 2, 4, 2).unwrap(),
            [1.5, 5.5, 9.5, 13.5]
        );
        assert_eq!(
            downsample_f32(&values, 4, 4, 1, 2).unwrap(),
            [2.5, 10.5, 4.5, 12.5]
        );
        assert_eq!(downsample_f32(&values, 4, 2, 2, 1).unwrap(), values);
        assert_eq!(
            downsample_f32(&values[..3], 1, 1, 3, 1).unwrap(),
            values[..3]
        );
    }

    #[test]
    fn gaussian_normalizes_and_extends_small_frames_on_both_axes() {
        for factor in 1..=16 {
            for (w, h) in [(1, 1), (1, 2), (3, 1), (5, 7)] {
                let frame = [1, 58, 255, 99].repeat(w * h);
                assert_eq!(gaussian_rgba(&frame, w, h, factor).unwrap(), frame);
            }
        }
        let pair = [0, 255, 72, 0, 255, 0, 72, 255];
        assert_eq!(gaussian_rgba(&pair, 2, 1, 1).unwrap(), pair);
        // At sigma 0.5 a side tap weighs 0.106507. The first sample
        // sees the second twice and the second sees the first once.
        let expected = [54, 201, 72, 54, 228, 27, 72, 228];
        assert_eq!(gaussian_rgba(&pair, 2, 1, 2).unwrap(), expected);
        assert_eq!(gaussian_rgba(&pair, 1, 2, 2).unwrap(), expected);

        // A central impulse exercises both passes and the final rounding.
        let mut impulse = [0; 36];
        impulse[16] = 255;
        let blurred = gaussian_rgba(&impulse, 3, 3, 2).unwrap();
        let red: Vec<_> = blurred
            .as_chunks::<4>()
            .0
            .iter()
            .map(|pixel| pixel[0])
            .collect();
        assert_eq!(red, [12, 43, 6, 43, 158, 21, 6, 21, 3]);
    }

    #[test]
    fn malformed_dimensions_factors_and_floats_fail() {
        assert!(downsample_rgba(&[], 0, 0, 1).is_none());
        assert!(downsample_f32(&[], 0, 0, 1, 1).is_none());
        assert!(gaussian_rgba(&[], 0, 0, 1).is_none());
        for (w, h) in [(0, 1), (1, 0), (2, 1), (usize::MAX, 2)] {
            assert!(downsample_rgba(&[0; 4], w, h, 1).is_none());
            assert!(downsample_f32(&[0.], w, h, 1, 1).is_none());
            assert!(gaussian_rgba(&[0; 4], w, h, 1).is_none());
        }
        for factor in [0, 17, usize::MAX] {
            assert!(gaussian_rgba(&[0; 4], 1, 1, factor).is_none());
            assert!(downsample_rgba(&[0; 4], 1, 1, factor).is_none());
            assert!(downsample_f32(&[0.], 1, 1, 1, factor).is_none());
        }
        assert!(downsample_f32(&[1.; 6], 2, 3, 1, 2).is_none());
        assert!(downsample_rgba(&[0; 24], 3, 2, 2).is_none());
        assert!(downsample_f32(&[1.], 1, 1, 0, 1).is_none());
        assert!(downsample_f32(&[1.; 5], 1, 1, 5, 1).is_none());
        for v in [f32::NAN, f32::INFINITY, f32::MAX] {
            assert!(downsample_f32(&[v; 4], 2, 2, 1, 2).is_none());
        }
        let max = crate::lidar::MAX_RAYS;
        assert_eq!(sampled_len(4 * max, max, 1, 4, 1), Some(4 * max));
        assert_eq!(sampled_len(max + 1, max + 1, 1, 1, 1), None);
    }
}
