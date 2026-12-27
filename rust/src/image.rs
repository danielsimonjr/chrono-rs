//! Camera image processing on the CPU or in WebAssembly. Operations keep
//! input row order. Each frame has 1 to [crate::lidar::MAX_RAYS] pixels.
mod compare;
mod exposure;
mod filter;
mod noise;
mod tensor;
pub use compare::{abs_diff_rgba8, compare_rgba8, invalid_compare_report, ImageCompare};
pub use exposure::ExposureCorrect;
pub use filter::{
    downsample_f32, downsample_gray, downsample_rgba, downsample_u16, gaussian_rgba,
    gaussian_rgba_in_place,
};
pub use noise::CameraNoise;
pub use tensor::{normalize, rgb_f32, rgba_tensor, tensor_rgba, Layout};

pub mod physical;
use crate::lidar::MAX_RAYS;

pub(crate) fn pixels(len: usize, channels: usize) -> Option<usize> {
    let count = len.checked_div(channels)?;
    (len.is_multiple_of(channels) && (1..=MAX_RAYS).contains(&count)).then_some(count)
}

/// Arithmetic RGB mean, truncated to a byte. Alpha is ignored.
pub fn grayscale(rgba: &[u8]) -> Option<Vec<u8>> {
    pixels(rgba.len(), 4)?;
    Some(
        rgba.as_chunks::<4>()
            .0
            .iter()
            .map(|&[r, g, b, _]| ((u16::from(r) + u16::from(g) + u16::from(b)) / 3) as u8)
            .collect(),
    )
}

/// Display a finite scalar depth map as opaque grayscale RGBA8. A missing
/// range selects the frame extrema, with uniform frames mapped to black.
pub fn depth_rgba(depth: &[f32], range: Option<[f32; 2]>) -> Option<Vec<u8>> {
    let count = pixels(depth.len(), 1)?;
    if !depth.iter().all(|x| x.is_finite()) {
        return None;
    }
    let [min, max] = range.unwrap_or_else(|| {
        depth
            .iter()
            .fold([depth[0]; 2], |[lo, hi], &x| [lo.min(x), hi.max(x)])
    });
    let span = max - min;
    if !span.is_finite() || span < 0. || (span == 0. && range.is_some()) {
        return None;
    }
    let mut out = Vec::with_capacity(4 * count);
    for &z in depth {
        let intensity = if span == 0. {
            0
        } else {
            ((z - min) / span * 255.) as u8
        };
        out.extend([intensity, intensity, intensity, 255]);
    }
    Some(out)
}

/// Map finite XYZ normals to opaque RGB with each component in `[-1,1]`.
/// Use Chrono's 255.999 scale and clamp out-of-range components.
pub fn normal_rgba(normals: &[f32]) -> Option<Vec<u8>> {
    let count = pixels(normals.len(), 3)?;
    let mut out = Vec::with_capacity(4 * count);
    for xyz in normals.as_chunks::<3>().0 {
        for &n in xyz {
            if !n.is_finite() {
                return None;
            }
            let scaled = ((f64::from(n) + 1.) * 0.5) as f32;
            out.push((f64::from(scaled) * 255.999) as u8);
        }
        out.push(255);
    }
    Some(out)
}

/// Convert finite, interleaved RGBA values from `[0,1]` to bytes. Out-of-range
/// values saturate at the nearest endpoint before quantization.
pub fn rgba8(values: &[f32]) -> Option<Vec<u8>> {
    pixels(values.len(), 4)?;
    values
        .iter()
        .map(|&x| x.is_finite().then_some((x * 255.) as u8))
        .collect()
}

/// `cuda_image_half4_to_uint16_t4` of image_ops.cu: each RGBA value is
/// clamped to `[0,1]` and truncated after the scale 65534.999f, which is
/// 65535 in f32, so 1 becomes 65535. A NaN becomes 1, as with the `fminf` and
/// `fmaxf` of the kernel.
pub fn rgba16(values: &[f32]) -> Option<Vec<u16>> {
    pixels(values.len(), 4)?;
    Some(values.iter().map(|&x| unit16(x)).collect())
}

/// One value of [rgba16].
pub(crate) fn unit16(x: f32) -> u16 {
    (0f32.max(x.min(1.)) * 65534.999) as u16
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_range_colors_and_opaque_depth() {
        assert_eq!(
            grayscale(&[255, 255, 255, 0, 12, 20, 64, 1]).unwrap(),
            [255, 32]
        );
        assert_eq!(
            depth_rgba(&[2., 4., 6.], None).unwrap(),
            [0, 0, 0, 255, 127, 127, 127, 255, 255, 255, 255, 255]
        );
        assert_eq!(depth_rgba(&[3.], None).unwrap(), [0, 0, 0, 255]);
        assert_eq!(
            depth_rgba(&[0., 3., 9.], Some([2., 6.])).unwrap(),
            [0, 0, 0, 255, 63, 63, 63, 255, 255, 255, 255, 255]
        );
        assert_eq!(
            normal_rgba(&[-1., 0., 1., 2., -2., 0.5]).unwrap(),
            [0, 127, 255, 255, 255, 0, 191, 255]
        );
        assert_eq!(rgba8(&[0.5, -1., 1.1, 0.8]).unwrap(), [127, 0, 255, 204]);
        assert_eq!(
            rgba16(&[0.5, -1., 1., f32::NAN]).unwrap(),
            [32767, 0, 65535, 65535]
        );
    }

    #[test]
    fn malformed_frames_are_rejected() {
        assert!(pixels(4 * (MAX_RAYS + 1), 4).is_none());
        assert!(grayscale(&[]).is_none());
        assert!(grayscale(&[1, 2, 3]).is_none());
        assert!(normal_rgba(&[1., -1.]).is_none());
        assert!(normal_rgba(&[0., 0., f32::NAN]).is_none());
        assert!(depth_rgba(&[f32::INFINITY], None).is_none());
        assert!(depth_rgba(&[1.], Some([1., 1.])).is_none());
        assert!(depth_rgba(&[1.], Some([2., 1.])).is_none());
        assert!(rgba8(&[f32::NEG_INFINITY; 4]).is_none());
        assert!(rgba16(&[0.; 3]).is_none());
    }
}
