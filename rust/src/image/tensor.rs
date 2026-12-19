//! Camera tensor conversions following Chrono's `cuda/nn_prep.cu` kernels.
use super::pixels;
use crate::lidar::MAX_RAYS;

/// Placement of the four RGBA channels in a row-major image tensor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// Height, width, channel. Each pixel contains four consecutive values.
    Hwc,
    /// Channel, height, width. Each channel occupies a separate image plane.
    Chw,
}

impl Layout {
    fn index(self, interleaved: usize, count: usize) -> usize {
        match self {
            Self::Hwc => interleaved,
            Self::Chw => (interleaved % 4) * count + interleaved / 4,
        }
    }
}

/// Discard alpha and return interleaved RGB floats in the original 0–255 range.
/// The input must contain one to [MAX_RAYS] complete RGBA pixels.
pub fn rgb_f32(rgba: &[u8]) -> Option<Vec<f32>> {
    let count = pixels(rgba.len(), 4)?;
    let mut rgb = Vec::with_capacity(3 * count);
    for &[r, g, b, _] in rgba.as_chunks::<4>().0 {
        rgb.extend([r, g, b].map(f32::from));
    }
    Some(rgb)
}

/// Map every byte of an interleaved RGBA image, including alpha, to `[-1, 1]`.
/// The input must contain one to [MAX_RAYS] complete pixels.
pub fn rgba_tensor(rgba: &[u8], layout: Layout) -> Option<Vec<f32>> {
    let count = pixels(rgba.len(), 4)?;
    let mut tensor = vec![0.; rgba.len()];
    for (index, &byte) in rgba.iter().enumerate() {
        // The source kernel uses a double-precision divisor before storing f32.
        tensor[layout.index(index, count)] = (f64::from(byte) / 127.5 - 1.) as f32;
    }
    Some(tensor)
}

/// Convert finite normalized RGBA values back to interleaved bytes.
/// Chrono scales by 127.99 and truncates. Values outside `[-1, 1]` saturate
/// to the nearest endpoint. Empty or incomplete frames are rejected.
pub fn tensor_rgba(values: &[f32], layout: Layout) -> Option<Vec<u8>> {
    let count = pixels(values.len(), 4)?;
    let mut rgba = Vec::with_capacity(values.len());
    for index in 0..values.len() {
        let value = values[layout.index(index, count)];
        if !value.is_finite() {
            return None;
        }
        rgba.push(((f64::from(value) + 1.) * 127.99) as u8);
    }
    Some(rgba)
}

/// Apply `(value + add) * mult` in place to one through `4 * MAX_RAYS` floats.
/// Invalid lengths, nonfinite inputs and overflow leave the slice unchanged.
pub fn normalize(values: &mut [f32], add: f32, mult: f32) -> Option<()> {
    let transform = |value: f32| (value + add) * mult;
    if !(1..=4 * MAX_RAYS).contains(&values.len())
        || !add.is_finite()
        || !mult.is_finite()
        || values.iter().any(|&value| !transform(value).is_finite())
    {
        return None;
    }
    for value in values {
        *value = transform(*value);
    }
    Some(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interleaved_rgb_and_normalized_rgba_planes() {
        let bytes = [0, 255, 85, 170, 255, 0, 170, 85];
        assert_eq!(rgb_f32(&bytes).unwrap(), [0., 255., 85., 255., 0., 170.]);
        let t = 1_f32 / 3.;
        assert_eq!(
            rgba_tensor(&bytes, Layout::Hwc).unwrap(),
            [-1., 1., -t, t, 1., -1., t, -t]
        );
        assert_eq!(
            rgba_tensor(&bytes, Layout::Chw).unwrap(),
            [-1., 1., 1., -1., -t, t, t, -t]
        );
    }

    #[test]
    fn every_byte_round_trips_in_both_layouts() {
        let bytes: Vec<_> = (0..=u8::MAX).collect();
        for layout in [Layout::Hwc, Layout::Chw] {
            let tensor = rgba_tensor(&bytes, layout).unwrap();
            assert_eq!(tensor_rgba(&tensor, layout).unwrap(), bytes);
        }
    }

    #[test]
    fn inverse_truncates_and_saturates_only_finite_values() {
        let input = [-f32::MAX, 0., 0.5, f32::MAX];
        assert_eq!(
            tensor_rgba(&input, Layout::Hwc).unwrap(),
            [0, 127, 191, 255]
        );
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert!(tensor_rgba(&[0., 0., 0., bad], Layout::Chw).is_none());
        }
        for len in [0, 1, 3, 5] {
            assert!(rgb_f32(&[0; 5][..len]).is_none());
            assert!(rgba_tensor(&[0; 5][..len], Layout::Chw).is_none());
            assert!(tensor_rgba(&[0.; 5][..len], Layout::Hwc).is_none());
        }
    }

    #[test]
    fn normalization_adds_before_scaling_and_rejects_partial_updates() {
        let mut data = [0., 1., 2.];
        normalize(&mut data, -1., 2.).unwrap();
        assert_eq!(data, [-2., 0., 2.]);
        assert!(normalize(&mut [], 0., 1.).is_none());
        for (last, add, mult) in [
            (f32::MAX, 0., 2.),
            (f32::MAX, f32::MAX, 0.),
            (f32::NAN, 1., 2.),
            (1., f32::INFINITY, 0.),
            (1., 0., f32::NEG_INFINITY),
        ] {
            let mut values = [1., 2., last];
            let before = values.map(f32::to_bits);
            assert!(normalize(&mut values, add, mult).is_none());
            assert_eq!(values.map(f32::to_bits), before);
        }
    }
}
