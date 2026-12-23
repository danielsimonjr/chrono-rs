//! The denoiser of the color cameras.
//!
//! `ChCameraSensor` and `ChPhysCameraSensor` take `use_denoiser` to run the
//! OptiX AI denoiser, a trained network that ships with the OptiX driver and
//! not with Chrono. This is not that network. It is the edge-avoiding à-trous
//! wavelet filter of Dammertz, Sewtz, Hanika and Lensch (High Performance
//! Graphics), guided by the albedo and normal buffers that the OptiX
//! denoiser also takes. `rust/gpu/shaders/denoise.wgsl` is its GPU form.

use crate::{math::Vec3, rays::ColorPixel};

/// The most passes: the last one reaches 2^(passes + 1) pixels away.
pub const MAX_PASSES: u32 = 8;

/// The B3 spline of the five taps of a pass in each direction.
pub const TAPS: [f64; 5] = [1. / 16., 1. / 4., 3. / 8., 1. / 4., 1. / 16.];

/// An edge-avoiding à-trous filter of linear colors.
///
/// Pass `i` mixes a pixel with its 5 × 5 neighbours `2^i` pixels apart, with
/// the weight of [TAPS] in each direction times
/// `exp(-|Δcolor|² / (σ_color² 4^-i) - |Δalbedo|² / σ_albedo² - |Δnormal|² / σ_normal²)`,
/// and divides by the sum of the weights. Neighbours outside the image are
/// left out. The color sigma halves with each pass, as in the paper. An
/// infinite sigma turns its term off. Colors are linear light, before the
/// gamma of the camera.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Denoiser {
    /// 1 to [MAX_PASSES].
    pub passes: u32,
    /// In linear color, above 0.
    pub sigma_color: f64,
    /// In albedo, above 0.
    pub sigma_albedo: f64,
    /// In units of the normal vector, above 0.
    pub sigma_normal: f64,
}

impl Default for Denoiser {
    /// Five passes, a footprint of 125 pixels, guided by albedo and normal
    /// only: at one sample per pixel the color term keeps the outliers of a
    /// path tracer (rust/tests/camera_denoise.rs measures both).
    fn default() -> Self {
        Self {
            passes: 5,
            sigma_color: f64::INFINITY,
            sigma_albedo: 0.1,
            sigma_normal: 0.3,
        }
    }
}

/// The parameters of one pass: step in pixels and the inverse squares of the
/// three sigmas.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pass {
    pub step: usize,
    pub color: f64,
    pub albedo: f64,
    pub normal: f64,
}

impl Denoiser {
    /// Passes in range and sigmas above 0, infinity included, whose inverse
    /// squares in every pass are finite in f32, the precision of the GPU
    /// form: a smaller sigma would weigh the centre with `0 × ∞`.
    pub fn valid(&self) -> bool {
        let sigmas = [self.sigma_color, self.sigma_albedo, self.sigma_normal];
        (1..=MAX_PASSES).contains(&self.passes)
            && sigmas.iter().all(|&s| s > 0.)
            && (self.passes(self.passes - 1).into_iter()).all(|v| (v as f32).is_finite())
    }

    // The inverse squares of the color, albedo and normal sigmas in pass `i`.
    fn passes(&self, i: u32) -> [f64; 3] {
        let inverse = |s: f64| 1. / (s * s);
        [
            inverse(self.sigma_color) * 4f64.powi(i as i32),
            inverse(self.sigma_albedo),
            inverse(self.sigma_normal),
        ]
    }

    /// The passes in order, or `None` for an invalid denoiser.
    pub fn schedule(&self) -> Option<Vec<Pass>> {
        self.valid().then(|| {
            (0..self.passes)
                .map(|i| {
                    let [color, albedo, normal] = self.passes(i);
                    Pass {
                        step: 1 << i,
                        color,
                        albedo,
                        normal,
                    }
                })
                .collect()
        })
    }

    /// Whether the filter accepts an image: a valid denoiser, `width` times
    /// `height` pixels and colors, albedos and normals that are finite in
    /// f32, the precision of the GPU form, so that both forms refuse the
    /// same images.
    pub fn accepts(&self, width: usize, height: usize, pixels: &[ColorPixel]) -> bool {
        let finite = |v: Vec3| [v.x, v.y, v.z].iter().all(|c| (*c as f32).is_finite());
        self.valid()
            && width.checked_mul(height) == Some(pixels.len())
            && !pixels.is_empty()
            && (pixels.iter()).all(|p| finite(p.color) && finite(p.albedo) && finite(p.normal))
    }

    /// Filter the colors of an image in place, rows from the bottom as
    /// [crate::rays::ColorCamera::render] gives them. `None` with the image
    /// unchanged unless [Self::accepts] holds or for a lack of memory. One
    /// [Vec3] per pixel is the extra memory.
    pub fn apply(&self, width: usize, height: usize, pixels: &mut [ColorPixel]) -> Option<()> {
        if !self.accepts(width, height, pixels) {
            return None;
        }
        // The pixels hold the output of a pass, a copy of their colors its input.
        let mut source = Vec::new();
        source.try_reserve_exact(pixels.len()).ok()?;
        source.extend(pixels.iter().map(|p| p.color));
        for (k, pass) in self.schedule()?.into_iter().enumerate() {
            if k > 0 {
                source
                    .iter_mut()
                    .zip(pixels.iter())
                    .for_each(|(s, p)| *s = p.color);
            }
            for i in 0..pixels.len() {
                pixels[i].color = filtered(width, height, pixels, &source, pass, i);
            }
        }
        Some(())
    }
}

/// `denoiseMain` of the Metal back-end of Chrono::Sensor
/// (metal/shaders/ChMetalRTShaderMSL.h), the despeckle pass that its color
/// camera runs with `use_denoiser`. Each pixel takes the range and the mean
/// of itself and its 8 neighbours (edges repeat the border pixels) and moves
/// toward the mean by `k = clamp((r - 0.05) 3.5, 0, 0.9)`, with `r` the
/// largest range of the three channels: flat regions keep their colors,
/// noisy ones are smoothed. The fourth value of each pixel passes unchanged.
/// The arithmetic is the one of the kernel in f32, in its order.
///
/// `rgba` holds `width` times `height` pixels of four f32 values, rows in
/// either order. The comment of the kernel says that it clamps each pixel to
/// the range of its neighbours to remove isolated speckles; the code does
/// not, so a speckle in a flat region stays and spreads into its neighbours.
/// The documented default clamps the colors of the pixel to the range of its
/// neighbours before the blend; `compiled_quirks` gives the compiled result.
/// `None`, with the image unchanged, for another size, more than
/// [crate::lidar::MAX_RAYS] pixels, a value that is not finite or a lack of
/// memory. One copy of the image is the extra memory.
pub fn despeckle(
    width: usize,
    height: usize,
    rgba: &mut [f32],
    compiled_quirks: bool,
) -> Option<()> {
    let count = width.checked_mul(height)?;
    let valid = (1..=crate::lidar::MAX_RAYS).contains(&count)
        && count.checked_mul(4) == Some(rgba.len())
        && rgba.iter().all(|v| v.is_finite());
    if !valid {
        return None;
    }
    let mut source = Vec::new();
    source.try_reserve_exact(rgba.len()).ok()?;
    source.extend_from_slice(rgba);
    let read = |x: usize, y: usize| {
        let i = 4 * (y * width + x);
        [source[i], source[i + 1], source[i + 2]]
    };
    for y in 0..height {
        for x in 0..width {
            let centre = read(x, y);
            let (mut low, mut high, mut sum) = ([1e9_f32; 3], [-1e9_f32; 3], centre);
            let mut count = 1;
            for dy in -1..=1_isize {
                for dx in -1..=1_isize {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    let qx = x.saturating_add_signed(dx).min(width - 1);
                    let qy = y.saturating_add_signed(dy).min(height - 1);
                    let s = read(qx, qy);
                    for c in 0..3 {
                        low[c] = low[c].min(s[c]);
                        high[c] = high[c].max(s[c]);
                        sum[c] += s[c];
                    }
                    count += 1;
                }
            }
            let mean = sum.map(|v| v / count as f32);
            let range = [0, 1, 2].map(|c| high[c] - low[c]);
            let r = range[0].max(range[1].max(range[2]));
            // MSL clamp = min(max(v, 0), 0.9); the same for the finite inputs.
            let k = ((r - 0.05) * 3.5).clamp(0., 0.9);
            let i = 4 * (y * width + x);
            for c in 0..3 {
                let own = if compiled_quirks {
                    centre[c]
                } else {
                    centre[c].max(low[c]).min(high[c])
                };
                rgba[i + c] = own + (mean[c] - own) * k;
            }
        }
    }
    Some(())
}

// One pixel of one pass.
fn filtered(
    width: usize,
    height: usize,
    guide: &[ColorPixel],
    source: &[Vec3],
    pass: Pass,
    i: usize,
) -> Vec3 {
    let (x, y) = (i % width, i / width);
    let (color, albedo, normal) = (source[i], guide[i].albedo, guide[i].normal);
    let (mut sum, mut total) = (Vec3::ZERO, 0.);
    for (dy, ky) in TAPS.iter().enumerate() {
        let Some(qy) = (y + dy * pass.step)
            .checked_sub(2 * pass.step)
            .filter(|&v| v < height)
        else {
            continue;
        };
        for (dx, kx) in TAPS.iter().enumerate() {
            let Some(qx) = (x + dx * pass.step)
                .checked_sub(2 * pass.step)
                .filter(|&v| v < width)
            else {
                continue;
            };
            let q = qy * width + qx;
            // A term with an infinite sigma is off, whatever the difference.
            let term = |v: Vec3, factor: f64| if factor == 0. { 0. } else { v.dot(v) * factor };
            let distance = term(source[q] - color, pass.color)
                + term(guide[q].albedo - albedo, pass.albedo)
                + term(guide[q].normal - normal, pass.normal);
            let weight = kx * ky * (-distance).exp();
            sum += source[q] * weight;
            total += weight;
        }
    }
    sum / total
}

#[cfg(test)]
mod tests {
    use super::*;

    fn image(width: usize, height: usize, color: impl Fn(usize) -> Vec3) -> Vec<ColorPixel> {
        (0..width * height)
            .map(|i| ColorPixel {
                color: color(i),
                albedo: Vec3::splat(0.5),
                normal: Vec3::Z,
                ..ColorPixel::default()
            })
            .collect()
    }

    #[test]
    fn the_color_sigma_halves_with_each_pass() {
        let denoiser = Denoiser {
            passes: 4,
            sigma_color: 0.5,
            sigma_albedo: 0.25,
            sigma_normal: 2.,
        };
        let schedule = denoiser.schedule().unwrap();
        for (i, pass) in schedule.iter().enumerate() {
            assert_eq!(pass.step, 1 << i);
            assert_eq!(pass.color, 4. * 4f64.powi(i as i32));
            assert_eq!((pass.albedo, pass.normal), (16., 0.25));
        }
    }

    #[test]
    fn a_constant_image_stays_constant() {
        let mut pixels = image(37, 23, |_| Vec3::new(0.25, 0.5, 0.75));
        Denoiser::default().apply(37, 23, &mut pixels).unwrap();
        assert!(pixels
            .iter()
            .all(|p| (p.color - Vec3::new(0.25, 0.5, 0.75)).norm() <= 1e-15));
    }

    #[test]
    fn a_tiny_color_sigma_keeps_the_image() {
        let noise = |i: usize| Vec3::splat(((i * 7919) % 101) as f64 / 100.);
        let mut pixels = image(16, 9, noise);
        let sharp = Denoiser {
            sigma_color: 1e-6,
            ..Denoiser::default()
        };
        assert!(sharp.valid());
        sharp.apply(16, 9, &mut pixels).unwrap();
        assert!(pixels
            .iter()
            .enumerate()
            .all(|(i, p)| (p.color - noise(i)).norm() <= 1e-12));
    }

    #[test]
    fn invalid_input_leaves_the_image_unchanged() {
        let original = image(4, 3, |i| Vec3::splat(i as f64));
        let mut pixels = original.clone();
        let base = Denoiser::default();
        for denoiser in [
            Denoiser { passes: 0, ..base },
            Denoiser {
                passes: MAX_PASSES + 1,
                ..base
            },
            Denoiser {
                sigma_color: 0.,
                ..base
            },
            Denoiser {
                sigma_albedo: f64::NAN,
                ..base
            },
            Denoiser {
                sigma_normal: -1.,
                ..base
            },
            // An inverse square that overflows f32 in some pass.
            Denoiser {
                sigma_color: 1e-200,
                ..base
            },
            Denoiser {
                sigma_color: 1e-21,
                ..base
            },
            Denoiser {
                sigma_albedo: 1e-20,
                ..base
            },
        ] {
            assert!(denoiser.apply(4, 3, &mut pixels).is_none());
            assert_eq!(pixels, original);
        }
        assert!(base.apply(3, 3, &mut pixels).is_none());
        assert!(base.apply(usize::MAX, 2, &mut pixels).is_none());
        assert!(base.apply(0, 0, &mut []).is_none());
        pixels[5].normal.x = f64::NAN;
        let marked = pixels.clone();
        assert!(base.apply(4, 3, &mut pixels).is_none());
        assert_eq!(format!("{pixels:?}"), format!("{marked:?}"));
        let infinite = Denoiser {
            sigma_albedo: f64::INFINITY,
            sigma_normal: f64::INFINITY,
            ..base
        };
        assert!(infinite.apply(4, 3, &mut original.clone()).is_some());
        // Values that are finite in f64 but not in f32, the precision of the
        // GPU form, are refused as the GPU form refuses them.
        for value in [1e39, -1e39, f64::INFINITY] {
            let mut pixels = original.clone();
            pixels[7].color.y = value;
            let marked = pixels.clone();
            assert!(base.apply(4, 3, &mut pixels).is_none(), "{value}");
            assert_eq!(pixels, marked);
            let mut pixels = original.clone();
            pixels[2].albedo.z = value;
            assert!(base.apply(4, 3, &mut pixels).is_none(), "{value}");
        }
    }

    #[test]
    fn a_term_with_an_infinite_sigma_never_weighs_the_neighbours() {
        // Colors 3e38 apart: their difference overflows f32, and with the
        // default infinite color sigma the term must stay off instead of
        // giving 0 × ∞. The guides are the same, so all neighbours count.
        let mut pixels = image(1, 5, |i| Vec3::splat(if i == 2 { 3e38 } else { 0. }));
        pixels[0].color = Vec3::splat(-3e38);
        Denoiser::default().apply(1, 5, &mut pixels).unwrap();
        assert!(pixels.iter().all(|p| p.color.is_finite()));
        // An image of one column: the taps outside the image are left out.
        let mut column = image(1, 7, |i| Vec3::splat(i as f64));
        Denoiser {
            passes: 1,
            ..Denoiser::default()
        }
        .apply(1, 7, &mut column)
        .unwrap();
        assert!((column[3].color.x - 3.).abs() <= 1e-15);
        let edge = (0.25 * 0. + 0.375 * 1. + 0.25 * 2. + 0.0625 * 3.) / 0.9375;
        assert!((column[1].color.x - edge).abs() <= 1e-15);
        // A zero albedo is a guide like any other.
        let mut dark = image(3, 1, |i| Vec3::splat(i as f64));
        dark.iter_mut().for_each(|p| p.albedo = Vec3::ZERO);
        Denoiser::default().apply(3, 1, &mut dark).unwrap();
        assert!(dark.iter().all(|p| p.color.is_finite()));
    }
}
