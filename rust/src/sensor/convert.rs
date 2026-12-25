//! The conversions of ChFilterImageOps between the image buffers of a camera,
//! once with the CUDA kernels of image_ops.cu and once with the code of the
//! back-ends without CUDA, and the images that ChFilterVisualize shows.
//! Images are packed row by row in the order of the input.

use super::access::SensorFrame;
use super::base::BufferKind;
use super::formulas::Formulas;
use crate::image::{self, pixels};

// to_byte_unit and ToByte of the C++: rounded, a NaN becomes 255.
fn unit8(v: f32) -> u8 {
    (0f32.max(1f32.min(v)) * 255. + 0.5) as u8
}

// to_byte: truncated, a NaN becomes 255.
fn byte(v: f32) -> u8 {
    0f32.max(255f32.min(v)) as u8
}

fn gray(v: u8) -> [u8; 4] {
    [v, v, v, 255]
}

// The least and greatest finite value, starting from the given bounds.
fn finite_range(values: impl Iterator<Item = f32>, low: f32, high: f32) -> (f32, f32) {
    values
        .filter(|v| v.is_finite())
        .fold((low, high), |(a, b), v| (a.min(v), b.max(v)))
}

/// ChFilterRGBDHalf4ToImageHalf4: the color of each RGBD pixel with alpha 1.
pub fn rgbd_image(rgbd: &[f32]) -> Option<Vec<f32>> {
    pixels(rgbd.len(), 4)?;
    let image = rgbd.as_chunks::<4>().0.iter();
    Some(image.flat_map(|&[r, g, b, _]| [r, g, b, 1.]).collect())
}

/// ChFilterImageResize of the back-ends without CUDA: the nearest pixel up
/// and to the left. The OptiX build calls the linear resize of the closed NPP
/// library, which has no source to compare with. None for a wrong length, an
/// empty image or more pixels than a frame may have.
pub fn resize_nearest(
    image: &[u8],
    [width, height]: [usize; 2],
    channels: usize,
    [to_width, to_height]: [usize; 2],
) -> Option<Vec<u8>> {
    let scale = |i: usize, from: usize, to: usize| {
        ((i as f64 * from as f64 / to as f64) as usize).min(from - 1)
    };
    sample(
        image,
        [width, height],
        channels,
        [to_width, to_height],
        |x, y| (scale(x, width, to_width), scale(y, height, to_height)),
    )
}

/// ChFilterImgAlias of the back-ends without CUDA: every `factor`-th pixel
/// without an average, at least one along each edge. The CUDA kernel is
/// [image::downsample_rgba]. A factor of 0 is 1, as in the constructor.
pub fn decimate(
    image: &[u8],
    [width, height]: [usize; 2],
    channels: usize,
    factor: usize,
) -> Option<Vec<u8>> {
    let factor = factor.max(1);
    let to = [(width / factor).max(1), (height / factor).max(1)];
    sample(image, [width, height], channels, to, |x, y| {
        // A side that the factor exceeds has the single coordinate 0.
        (x * factor, y * factor)
    })
}

fn sample(
    image: &[u8],
    [width, height]: [usize; 2],
    channels: usize,
    [to_width, to_height]: [usize; 2],
    source: impl Fn(usize, usize) -> (usize, usize),
) -> Option<Vec<u8>> {
    if !(1..=4).contains(&channels) || width.checked_mul(height)? != pixels(image.len(), channels)?
    {
        return None;
    }
    let count = to_width.checked_mul(to_height)?;
    pixels(count, 1)?;
    let mut out = Vec::with_capacity(count * channels);
    for y in 0..to_height {
        for x in 0..to_width {
            let (sx, sy) = source(x, y);
            let at = (sy * width + sx) * channels;
            out.extend_from_slice(&image[at..at + channels]);
        }
    }
    Some(out)
}

impl Formulas {
    /// ChFilterImageHalf4ToRGBA8 on RGBA values. CUDA truncates `255 v` and
    /// is [image::rgba8], which refuses values that are not finite; the
    /// other back-ends round, and a NaN becomes 255.
    pub fn rgba8(self, rgba: &[f32]) -> Option<Vec<u8>> {
        if self == Self::Cuda {
            return image::rgba8(rgba);
        }
        pixels(rgba.len(), 4)?;
        Some(rgba.iter().map(|&v| unit8(v)).collect())
    }

    /// ChFilterImageHalf4ToRGBA16. CUDA is [image::rgba16]; the other
    /// back-ends round `65535 v`.
    pub fn rgba16(self, rgba: &[f32]) -> Option<Vec<u16>> {
        if self == Self::Cuda {
            return image::rgba16(rgba);
        }
        pixels(rgba.len(), 4)?;
        let unit16 = |v: f32| (0f32.max(1f32.min(v)) * 65535. + 0.5) as u16;
        Some(rgba.iter().map(|&v| unit16(v)).collect())
    }

    /// ChFilterRGBDHalf4ToR8: the distance of each pixel from the least
    /// (0) to the greatest (255) one of the frame. CUDA computes with half
    /// floats and truncates, and a frame of one distance is black. Its caller
    /// takes the range of all four channels, colors included
    /// (cuda_RGBDhalf4_to_uchar in image_ops.cu), although the filter shows the
    /// distance, and an image with one value everywhere is white, because the
    /// kernel divides zero by zero and the clamp takes 1 for a NaN;
    /// `compiled_quirks` gives these images. The other back-ends round and take
    /// the range of the finite distances. CUDA refuses values that are not
    /// finite as half floats.
    pub fn depth_gray(self, rgbd: &[f32], compiled_quirks: bool) -> Option<Vec<u8>> {
        pixels(rgbd.len(), 4)?;
        let distances = || rgbd.iter().skip(3).step_by(4).copied();
        if self == Self::Cpu {
            let (min, max) = match finite_range(distances(), f32::MAX, -f32::MAX) {
                (a, b) if b > a => (a, b),
                _ => (0., 1.),
            };
            let inverse = 1. / (max - min);
            return Some(distances().map(|d| unit8((d - min) * inverse)).collect());
        }
        if !rgbd.iter().all(|&v| round_half(v).is_finite()) {
            return None;
        }
        let (min, max) = if compiled_quirks {
            finite_range(rgbd.iter().copied(), f32::MAX, -f32::MAX)
        } else {
            finite_range(distances(), f32::MAX, -f32::MAX)
        };
        let [min, max] = [min, max].map(round_half);
        let span = round_half(max - min);
        let flat = if compiled_quirks { 255 } else { 0 };
        let shade = |d: f32| {
            let above = round_half(round_half(d) - min);
            (f64::from(round_half(above / span).clamp(0., 1.)) * 255.) as u8
        };
        Some(
            distances()
                .map(|d| if span == 0. { flat } else { shade(d) })
                .collect(),
        )
    }

    /// ChFilterDepthToRGBA8. CUDA shows near surfaces dark and is
    /// [image::depth_rgba]; the other back-ends show them bright, over the
    /// range of the finite depths, and truncate.
    pub fn depth_rgba(self, depth: &[f32]) -> Option<Vec<u8>> {
        if self == Self::Cuda {
            return image::depth_rgba(depth, None);
        }
        pixels(depth.len(), 1)?;
        let shade = depth_shade(depth);
        Some(
            depth
                .iter()
                .flat_map(|&d| gray(byte(255. * shade(d))))
                .collect(),
        )
    }

    /// ChFilterNormalToRGBA8 on XYZ normals. CUDA scales by 255.999 and is
    /// [image::normal_rgba], which refuses values that are not finite; the
    /// other back-ends scale by 255.
    pub fn normal_rgba(self, normals: &[f32]) -> Option<Vec<u8>> {
        if self == Self::Cuda {
            return image::normal_rgba(normals);
        }
        pixels(normals.len(), 3)?;
        let normals = normals.as_chunks::<3>().0.iter();
        let color = normals.flat_map(|n| {
            let [r, g, b] = n.map(|v| byte((v * 0.5 + 0.5) * 255.));
            [r, g, b, 255]
        });
        Some(color.collect())
    }
}

// 1 at the nearest and 0 at the farthest finite depth.
fn depth_shade(depth: &[f32]) -> impl Fn(f32) -> f32 {
    let (min, max) = finite_range(depth.iter().copied(), f32::MAX, 0.);
    let max = if max <= min { min + 1. } else { max };
    move |d| 1. - (d - min) / (max - min)
}

/// The elements of a buffer that ChFilterVisualize shows.
#[derive(Clone, Copy, Debug)]
pub enum View<'a> {
    /// Gray bytes.
    R8(&'a [u8]),
    Rgba8(&'a [u8]),
    /// Four values for each pixel.
    Rgba16(&'a [u16]),
    /// Color and distance.
    Rgbd(&'a [f32]),
    /// The class and the instance of each pixel.
    Semantic(&'a [[u16; 2]]),
    Depth(&'a [f32]),
    /// Three values for each pixel.
    Normal(&'a [f32]),
    /// Range and intensity of each beam.
    Di(&'a [[f32; 2]]),
    /// Range and amplitude of each return.
    Radar(&'a [[f32; 2]]),
}

impl View<'_> {
    /// The buffer kinds that ChFilterVisualize takes.
    pub const SHOWN: [BufferKind; 9] = [
        BufferKind::R8,
        BufferKind::Rgba8,
        BufferKind::Rgba16,
        BufferKind::RgbdHalf4,
        BufferKind::Semantic,
        BufferKind::Depth,
        BufferKind::Normal,
        BufferKind::Di,
        BufferKind::Radar,
    ];

    /// The opaque RGBA8 image that `ChFilterVisualize::Apply` uploads for the
    /// buffer, in the back-ends without CUDA (ChFilterVisualize.cpp:219-331):
    /// the OptiX build hands the raw numbers to OpenGL and refuses an RGBD
    /// buffer. Labels get a false color from their numbers, near surfaces are
    /// bright, lidar and radar show the range in red and the intensity or
    /// the amplitude in green. RGBA8 keeps its alpha; RGBA16 is rounded to
    /// bytes, as OpenGL does. None for an empty image or a wrong length.
    pub fn rgba8(self) -> Option<Vec<u8>> {
        let rounded = |values: &[f32], channels: usize, unit: fn(f32) -> f32| {
            pixels(values.len(), channels)?;
            let image = values.chunks_exact(channels);
            let color =
                image.flat_map(|p| [unit8(unit(p[0])), unit8(unit(p[1])), unit8(unit(p[2])), 255]);
            Some(color.collect())
        };
        // Red for the range, green for the strength over its scale.
        let returns = |values: &[[f32; 2]], normalize: bool| {
            pixels(values.len(), 1)?;
            let top = |i: usize| match values.iter().fold(0f32, |m, v| m.max(v[i])) {
                m if m <= 0. => 1.,
                m => m,
            };
            let (range, strength) = (top(0), if normalize { top(1) } else { 1. });
            let color = values
                .iter()
                .flat_map(|v| [unit8(1. - v[0] / range), unit8(v[1] / strength), 0, 255]);
            Some(color.collect())
        };
        match self {
            View::R8(v) => {
                pixels(v.len(), 1)?;
                Some(v.iter().flat_map(|&g| gray(g)).collect())
            }
            View::Rgba8(v) => {
                pixels(v.len(), 4)?;
                Some(v.to_vec())
            }
            View::Rgba16(v) => {
                pixels(v.len(), 4)?;
                let round = |v: u16| ((u32::from(v) * 255 + 32767) / 65535) as u8;
                Some(v.iter().map(|&v| round(v)).collect())
            }
            View::Rgbd(v) => rounded(v, 4, |v| v),
            View::Semantic(v) => {
                pixels(v.len(), 1)?;
                let mix = |[class, instance]: [u16; 2], a: u32, b: u32| {
                    (u32::from(class) * a + u32::from(instance) * b) as u8
                };
                let color = |&l: &[u16; 2]| [mix(l, 53, 97), mix(l, 101, 17), mix(l, 29, 193), 255];
                Some(v.iter().flat_map(color).collect())
            }
            View::Depth(v) => {
                pixels(v.len(), 1)?;
                let shade = depth_shade(v);
                let shade = |d: f32| if d.is_finite() { shade(d) } else { 0. };
                Some(v.iter().flat_map(|&d| gray(unit8(shade(d)))).collect())
            }
            View::Normal(v) => rounded(v, 3, |v| v * 0.5 + 0.5),
            View::Di(v) => returns(v, false),
            View::Radar(v) => returns(v, true),
        }
    }
}

/// The value of a half float.
pub fn half_to_f32(half: u16) -> f32 {
    let sign = if half >> 15 == 1 { -1. } else { 1. };
    let (exponent, fraction) = (half >> 10 & 31, f32::from(half & 1023));
    sign * match exponent {
        0 => fraction * 2f32.powi(-24),
        31 if fraction == 0. => f32::INFINITY,
        31 => f32::NAN,
        e => (1024. + fraction) * 2f32.powi(i32::from(e) - 25),
    }
}

/// The value of the half float nearest to `v`, ties to even, as
/// `__float2half` rounds. Infinite from 65520.
fn round_half(v: f32) -> f32 {
    if v.abs() >= 65520. {
        return f32::INFINITY.copysign(v);
    }
    // The spacing of the half floats around v: 11 significant bits, and
    // 2^-24 below the least normal number.
    let exponent = (v.to_bits() >> 23 & 255) as i32 - 127;
    let step = 2f32.powi(exponent.max(-14) - 10);
    (v / step).round_ties_even() * step
}

impl SensorFrame {
    /// The image of the buffer for a window or a canvas, see [View::rgba8].
    /// A dual lidar scan shows its strongest echo. None for a buffer
    /// that ChFilterVisualize does not take (Half4, Float4, point clouds).
    pub fn view_rgba8(&self) -> Option<Vec<u8>> {
        let bytes = self.bytes();
        let words = || -> Vec<u16> {
            let v = bytes.as_chunks::<2>().0.iter();
            v.map(|&b| u16::from_le_bytes(b)).collect()
        };
        let floats = || -> Vec<f32> {
            let v = bytes.as_chunks::<4>().0.iter();
            v.map(|&b| f32::from_le_bytes(b)).collect()
        };
        // Two floats of each element.
        let pairs = |stride: usize, second: usize| -> Vec<[f32; 2]> {
            let v = floats();
            v.chunks_exact(stride).map(|e| [e[0], e[second]]).collect()
        };
        match self.kind() {
            BufferKind::R8 => View::R8(bytes).rgba8(),
            BufferKind::Rgba8 => View::Rgba8(bytes).rgba8(),
            BufferKind::Rgba16 => View::Rgba16(&words()).rgba8(),
            BufferKind::RgbdHalf4 => {
                let v: Vec<f32> = words().into_iter().map(half_to_f32).collect();
                View::Rgbd(&v).rgba8()
            }
            BufferKind::Semantic => View::Semantic(words().as_chunks().0).rgba8(),
            BufferKind::Depth => View::Depth(&floats()).rgba8(),
            BufferKind::Normal => View::Normal(&floats()).rgba8(),
            BufferKind::Di => View::Di(&pairs(if self.meta.dual { 4 } else { 2 }, 1)).rgba8(),
            BufferKind::Radar => View::Radar(&pairs(8, 6)).rgba8(),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn half_floats_have_their_values() {
        for (half, value) in [
            (0x0000, 0.),
            (0x0001, 5.960_464_5e-8),
            (0x03ff, 6.097_555e-5),
            (0x0400, 6.103_515_6e-5),
            (0x3555, 0.333_251_95),
            (0x3c00, 1.),
            (0xc000, -2.),
            (0x7bff, 65504.),
            (0x7c00, f32::INFINITY),
            (0xfc00, f32::NEG_INFINITY),
        ] {
            assert_eq!(half_to_f32(half), value, "{half:#x}");
        }
        assert!(half_to_f32(0x7e00).is_nan() && half_to_f32(0x8000).is_sign_negative());
        // Neighbours differ by one unit in the last place, in order.
        for half in 0..0x7bff {
            let [low, high] = [half, half + 1].map(half_to_f32);
            assert!(low < high);
            // The values stay, and the middle goes to the even neighbour.
            let middle = 0.5 * (low + high);
            assert_eq!(round_half(low), low);
            assert_eq!(round_half(-low), -low);
            assert_eq!(round_half(middle), if half % 2 == 0 { low } else { high });
            assert_eq!(round_half(middle.next_down()), low);
            assert_eq!(round_half(middle.next_up()), high);
        }
        assert_eq!(round_half(65520f32.next_down()), 65504.);
        assert_eq!(round_half(-65520.), f32::NEG_INFINITY);
        assert!(round_half(f32::NAN).is_nan());
    }
}
