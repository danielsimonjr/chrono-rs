//! The lidar and radar filters on the raw f32 buffers of a sensor graph, as
//! the kernels of `chrono_sensor/cuda` take them: `PixelDI` (range in metres,
//! intensity), `PixelXYZI` (metres, intensity), `RadarReturn` and
//! `RadarXYZReturn` (8 values). The scans of [crate::lidar] and
//! [crate::radar] have their own functions; these ones reuse the same
//! formulas. An invalid buffer returns `None`.
use super::Formulas;
use crate::{
    lidar::{self, Lidar, Noise, Return, ReturnMode, MAX_RAYS},
    math::Vec3,
};

// A buffer of `width` values per element, with at most 4 * MAX_RAYS values.
fn elements(values: &[f32], width: usize) -> Option<usize> {
    let valid = (1..=4 * MAX_RAYS).contains(&values.len()) && values.len().is_multiple_of(width);
    (valid && values.iter().all(|v| v.is_finite())).then_some(values.len() / width)
}

fn buffer(length: usize) -> Option<Vec<f32>> {
    let mut out = Vec::new();
    out.try_reserve_exact(length).ok()?;
    Some(out)
}

fn finite(values: Vec<f32>) -> Option<Vec<f32>> {
    values.iter().all(|v| v.is_finite()).then_some(values)
}

/// `cuda_lidar_mean_reduce`, `cuda_lidar_strong_reduce`,
/// `cuda_lidar_first_reduce` and `cuda_lidar_dual_reduce`, or
/// ChFilterLidarReduce without CUDA: one beam for each square of
/// `2 * radius - 1` rays of a `PixelDI` buffer with `size` columns and rows.
/// Dual output has the strongest and then the first echo of each beam. The size
/// must be a multiple of the square, and no range or intensity is negative.
pub fn reduce(
    formulas: Formulas,
    di: &[f32],
    size: [usize; 2],
    radius: usize,
    mode: ReturnMode,
) -> Option<Vec<f32>> {
    let [w, h] = size;
    let side = radius.checked_mul(2)?.checked_sub(1)?;
    let count = elements(di, 2)?;
    if count > MAX_RAYS
        || count != w.checked_mul(h)?
        || !w.is_multiple_of(side)
        || !h.is_multiple_of(side)
        || di.iter().any(|&v| v < 0.)
    {
        return None;
    }
    let echoes = mode.returns_per_beam();
    let mut samples = Vec::new();
    samples.try_reserve_exact(side * side).ok()?;
    let mut out = buffer(2 * echoes * (w / side) * (h / side))?;
    for y in (0..h).step_by(side) {
        for x in (0..w).step_by(side) {
            samples.clear();
            for row in y..y + side {
                let start = 2 * (row * w + x);
                samples.extend(di[start..start + 2 * side].as_chunks::<2>().0.iter().map(
                    |&[range, intensity]| Return {
                        range: f64::from(range),
                        intensity: f64::from(intensity),
                        ..Return::default()
                    },
                ));
            }
            // The axis of the beam only places the point, which the buffer has not.
            let beam = formulas.reduce(&samples, mode, Vec3::ZERO)?;
            for echo in &beam[..echoes] {
                out.extend([echo.range as f32, echo.intensity as f32]);
            }
        }
    }
    finite(out)
}

/// `cuda_lidar_clip`: an intensity strictly below the threshold becomes zero,
/// with the default range.
pub fn clip(di: &[f32], threshold: f32, default_range: f32) -> Option<Vec<f32>> {
    elements(di, 2)?;
    if !threshold.is_finite() || !default_range.is_finite() {
        return None;
    }
    let mut out = buffer(di.len())?;
    for &[range, intensity] in di.as_chunks::<2>().0 {
        out.extend(if intensity < threshold {
            [default_range, 0.]
        } else {
            [range, intensity]
        });
    }
    Some(out)
}

/// `cuda_pointcloud_from_depth`, or `cuda_pointcloud_from_depth_dual_return`
/// with `dual`: the `PixelXYZI` points of a `PixelDI` buffer with `size`
/// columns and rows. The angles are the horizontal field of view and the
/// highest and the lowest elevation in radians.
pub fn point_cloud(
    di: &[f32],
    size: [usize; 2],
    h_fov: f32,
    max_elevation: f32,
    min_elevation: f32,
    dual: bool,
) -> Option<Vec<f32>> {
    let [width, height] = size;
    let echoes = if dual { 2 } else { 1 };
    let count = elements(di, 2)?;
    if count > MAX_RAYS || count != width.checked_mul(height)?.checked_mul(echoes)? {
        return None;
    }
    let [h_fov, max_elevation, min_elevation] =
        [h_fov, max_elevation, min_elevation].map(f64::from);
    let grid = Lidar::new(width, height, h_fov, min_elevation, max_elevation, 0., 1.)?;
    let mut out = buffer(4 * count)?;
    for (i, &[range, intensity]) in di.as_chunks::<2>().0.iter().enumerate() {
        let beam = i / echoes;
        let (azimuth, elevation) = grid.angles(beam % width, beam / width);
        let p = lidar::ray(azimuth, elevation) * f64::from(range);
        out.extend([p.x as f32, p.y as f32, p.z as f32, intensity]);
    }
    finite(out)
}

/// `cuda_lidar_noise_normal`, or ChFilterLidarNoiseXYZI without CUDA, on a
/// `PixelXYZI` buffer. Also returns the seed that continues the noise.
pub fn lidar_noise(
    formulas: Formulas,
    xyzi: &[f32],
    noise: Noise,
    mut seed: u32,
) -> Option<(Vec<f32>, u32)> {
    elements(xyzi, 4)?;
    let mut out = buffer(xyzi.len())?;
    for &point in xyzi.as_chunks::<4>().0 {
        let [x, y, z, i] = point.map(f64::from);
        let (p, i) = formulas.lidar_noise(noise, Vec3::new(x, y, z), i, &mut seed)?;
        out.extend([p.x, p.y, p.z, i].map(|v| v as f32));
    }
    Some((finite(out)?, seed))
}

/// `cuda_radar_pointcloud_from_angles`: `RadarReturn` (range, azimuth,
/// elevation, velocity x, y, z, amplitude, object) to `RadarXYZReturn`, where
/// the position replaces the first three values.
pub fn radar_points(returns: &[f32]) -> Option<Vec<f32>> {
    elements(returns, 8)?;
    let mut out = buffer(returns.len())?;
    for r in returns.as_chunks::<8>().0 {
        let [range, azimuth, elevation] = [r[0], r[1], r[2]].map(f64::from);
        let p = lidar::ray(azimuth, elevation) * range;
        out.extend([p.x as f32, p.y as f32, p.z as f32]);
        out.extend_from_slice(&r[3..]);
    }
    finite(out)
}

/// The points that ChFilterPCfromDepth (`PixelXYZI`, 4 values) or
/// ChFilterRadarXYZReturn (`RadarXYZReturn`, 8 values) keep, in order: the
/// ones with a positive intensity or amplitude. The count is the
/// `Beam_return_count` of the buffer.
pub fn compact(points: &mut Vec<f32>, width: usize) -> Option<usize> {
    let measure = match width {
        4 => 3,
        8 => 6,
        _ => return None,
    };
    let count = elements(points, width)?;
    let mut kept = 0;
    for i in 0..count {
        if points[width * i + measure] > 0. {
            points.copy_within(width * i..width * (i + 1), width * kept);
            kept += 1;
        }
    }
    points.truncate(width * kept);
    Some(kept)
}
