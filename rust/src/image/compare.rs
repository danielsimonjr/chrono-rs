//! ChSensorImageCompare.h: error statistics between two RGBA8 images and an
//! image of their absolute differences, in the arithmetic of the C++.
use super::pixels;
use std::fmt::Write;

/// `ImageCompareResult`. Errors are in 8-bit code units, signed as candidate
/// minus reference. Channels are R, G, B, A.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImageCompare {
    pub width: usize,
    pub height: usize,
    /// Per-channel absolute difference above which a pixel counts in
    /// [ImageCompare::frac_over_threshold].
    pub threshold: u32,
    pub rmse: [f64; 4],
    pub mae: [f64; 4],
    pub max_abs: [f64; 4],
    pub bias: [f64; 4],
    /// The four measures pooled over R, G and B.
    pub rmse_rgb: f64,
    pub mae_rgb: f64,
    pub max_abs_rgb: f64,
    pub bias_rgb: f64,
    /// Peak signal-to-noise ratio over R, G and B in dB, infinite for equal
    /// colour channels.
    pub psnr_rgb: f64,
    /// Fraction of the pixels whose largest RGB difference passes the threshold.
    pub frac_over_threshold: f64,
}

/// `CompareRGBA8(candidate, reference, threshold)` on packed RGBA8 bytes of a
/// `width` by `height` image; the C++ default threshold is 2. Returns `None`
/// where the C++ result is not valid: a size that is zero or does not match
/// the bytes of either image.
pub fn compare_rgba8(
    candidate: &[u8],
    reference: &[u8],
    width: usize,
    height: usize,
    threshold: u32,
) -> Option<ImageCompare> {
    let n = width.checked_mul(height)?;
    if pixels(candidate.len(), 4)? != n || reference.len() != candidate.len() {
        return None;
    }
    let (mut sse, mut sad, mut sbias, mut maxabs) = ([0f64; 4], [0f64; 4], [0f64; 4], [0f64; 4]);
    let mut over = 0u64;
    let (a, b) = (candidate.as_chunks::<4>().0, reference.as_chunks::<4>().0);
    for (pa, pb) in a.iter().zip(b) {
        let mut maxrgb = 0;
        for c in 0..4 {
            let d = i32::from(pa[c]) - i32::from(pb[c]);
            let ad = f64::from(d.abs());
            sse[c] += f64::from(d) * f64::from(d);
            sad[c] += ad;
            sbias[c] += f64::from(d);
            if ad > maxabs[c] {
                maxabs[c] = ad;
            }
            if c < 3 && d.abs() > maxrgb {
                maxrgb = d.abs();
            }
        }
        if maxrgb as u32 > threshold {
            over += 1;
        }
    }
    let count = n as f64;
    let mut r = ImageCompare {
        width,
        height,
        threshold,
        rmse: sse.map(|s| (s / count).sqrt()),
        mae: sad.map(|s| s / count),
        max_abs: maxabs,
        bias: sbias.map(|s| s / count),
        rmse_rgb: 0.,
        mae_rgb: 0.,
        max_abs_rgb: 0.,
        bias_rgb: 0.,
        psnr_rgb: 0.,
        frac_over_threshold: over as f64 / count,
    };
    let (mut sse_rgb, mut sad_rgb, mut sbias_rgb) = (0., 0., 0.);
    for c in 0..3 {
        sse_rgb += sse[c];
        sad_rgb += sad[c];
        sbias_rgb += sbias[c];
        r.max_abs_rgb = r.max_abs_rgb.max(maxabs[c]);
    }
    let mse_rgb = sse_rgb / (3. * count);
    r.rmse_rgb = mse_rgb.sqrt();
    r.mae_rgb = sad_rgb / (3. * count);
    r.bias_rgb = sbias_rgb / (3. * count);
    r.psnr_rgb = if mse_rgb <= 0. {
        f64::INFINITY
    } else {
        10. * (255. * 255. / mse_rgb).log10()
    };
    Some(r)
}

impl ImageCompare {
    /// The text of `PrintImageCompareResult(os, result, label)`: fixed
    /// notation with four decimals, two for the percentage.
    pub fn report(&self, label: &str) -> String {
        let mut s = String::from("==== Image comparison");
        if !label.is_empty() {
            let _ = write!(s, " [{label}]");
        }
        s.push_str(" (candidate vs reference) ====\n");
        let _ = writeln!(
            s,
            "  resolution : {} x {} ({} px)",
            self.width,
            self.height,
            self.width * self.height
        );
        let _ = writeln!(
            s,
            "  RGB        : RMSE={:.4}  MAE={:.4}  maxabs={:.4}  bias={:.4}  PSNR={:.4} dB",
            self.rmse_rgb, self.mae_rgb, self.max_abs_rgb, self.bias_rgb, self.psnr_rgb
        );
        for (c, name) in "RGBA".chars().enumerate() {
            let _ = writeln!(
                s,
                "    {name}       : RMSE={:.4}  MAE={:.4}  maxabs={:.4}  bias={:.4}",
                self.rmse[c], self.mae[c], self.max_abs[c], self.bias[c]
            );
        }
        let _ = writeln!(
            s,
            "  pixels with max|dRGB| > {} : {:.2} %",
            self.threshold,
            100. * self.frac_over_threshold
        );
        s.push_str("  (8-bit code units [0,255]; bias = candidate - reference)\n");
        s
    }
}

/// The text that `PrintImageCompareResult` writes for an invalid result.
pub fn invalid_compare_report(label: &str) -> String {
    let mut s = String::from("==== Image comparison");
    if !label.is_empty() {
        let _ = write!(s, " [{label}]");
    }
    s + " (candidate vs reference) ====\n  INVALID: null buffers or size mismatch\n"
}

/// `MakeAbsDiffRGBA8(candidate, reference, gain)`: each RGB byte is
/// `gain * |difference|` in f32, clamped to [0, 255] and rounded half up;
/// alpha is 255. The C++ default gain is 1. An image without pixels gives
/// no bytes. Returns `None` for bytes that do not match `width` by `height`
/// in either image, more than [crate::lidar::MAX_RAYS] pixels, or a gain
/// that is not finite, for which the C++ conversion of a NaN to a byte is
/// undefined.
pub fn abs_diff_rgba8(
    candidate: &[u8],
    reference: &[u8],
    width: usize,
    height: usize,
    gain: f32,
) -> Option<Vec<u8>> {
    let n = width.checked_mul(height)?;
    if n > crate::lidar::MAX_RAYS
        || candidate.len() != 4 * n
        || reference.len() != 4 * n
        || !gain.is_finite()
    {
        return None;
    }
    let clamp8 = |v: f32| (v.clamp(0., 255.) + 0.5) as u8;
    let mut out = Vec::new();
    out.try_reserve_exact(candidate.len()).ok()?;
    let (a, b) = (candidate.as_chunks::<4>().0, reference.as_chunks::<4>().0);
    for (pa, pb) in a.iter().zip(b) {
        for c in 0..3 {
            out.push(clamp8(
                gain * (i32::from(pa[c]) - i32::from(pb[c])).abs() as f32,
            ));
        }
        out.push(255);
    }
    Some(out)
}
