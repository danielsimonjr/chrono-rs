//! Compact sensor-local XYZI measurements following ChFilterPCfromDepth,
//! ChFilterLidarIntensityClip, ChFilterLidarNoiseXYZI and ChFilterSavePtCloud.
use super::{Lidar, Noise, Return, Vec3, MAX_RAYS};
use std::io::{self, Write};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    /// Flat index in the input scan, including any interleaved dual echoes.
    pub source: usize,
    /// Coordinates in the sensor frame, in metres.
    pub position: Vec3,
    pub intensity: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Cloud {
    pub points: Vec<Point>,
    /// Pass this seed to the next call for a continuous noise sequence.
    pub next_seed: u32,
}

impl Cloud {
    /// Write headerless X,Y,Z,intensity rows in input order. The source
    /// index is omitted to match Chrono's four-column point-cloud format.
    pub fn write_csv(&self, mut writer: impl Write) -> io::Result<()> {
        for point in &self.points {
            let p = point.position;
            writeln!(writer, "{},{},{},{}", p.x, p.y, p.z, point.intensity)?;
        }
        Ok(())
    }
}

fn valid(hit: &Return) -> bool {
    if !hit.range.is_finite()
        || hit.range < 0.
        || !hit.intensity.is_finite()
        || hit.intensity < 0.
        || !hit.point.is_finite()
    {
        return false;
    }
    if hit.range == 0. {
        return hit.intensity == 0. && hit.body.is_none() && hit.point == Vec3::ZERO;
    }
    // A positive range with no body is a valid mean over several objects.
    // Allow rounding from the direction and norm calculations.
    let scale = hit.range.max(f64::MIN_POSITIVE);
    ((hit.point / scale).norm() - hit.range / scale).abs() <= 32. * f64::EPSILON
}

impl Lidar {
    /// Replace each intensity strictly below the threshold with zero and
    /// place that sample at the fallback range along the nominal beam axis.
    /// This preserves rows and dual echoes. A positive fallback range is
    /// observable in the scan but its return has no associated body.
    pub fn clip(&self, scan: &[Return], threshold: f64, default_range: f64) -> Option<Vec<Return>> {
        let beams = self.width * self.height;
        if scan.len() > MAX_RAYS
            || (scan.len() != beams && scan.len() != beams * 2)
            || ![threshold, default_range]
                .iter()
                .all(|v| v.is_finite() && *v >= 0.)
        {
            return None;
        }
        let echoes = scan.len() / beams;
        let mut clipped = Vec::new();
        clipped.try_reserve_exact(scan.len()).ok()?;
        for (i, hit) in scan.iter().enumerate() {
            if !valid(hit) {
                return None;
            }
            let output = if hit.intensity >= threshold {
                *hit
            } else if default_range == 0. {
                Return::default()
            } else {
                let beam = i / echoes;
                let direction = self.direction(beam % self.width, beam / self.width)?;
                Return {
                    range: default_range,
                    point: direction * default_range,
                    ..Return::default()
                }
            };
            clipped.push(output);
        }
        Some(clipped)
    }
}

/// Compact a saved scan and perturb the retained points. Only positive
/// intensities at or above the threshold contribute. Clipped samples consume
/// no random draws. A retained point whose noisy intensity reaches zero
/// keeps its slot. The input scan is never modified.
///
/// Returns None on invalid scan data, negative or nonfinite parameters,
/// allocation failure or nonfinite output.
pub fn point_cloud(scan: &[Return], threshold: f64, noise: Noise, seed: u32) -> Option<Cloud> {
    compact(scan, threshold, noise, seed, |p, i, seed| {
        noise.apply(p, i, seed)
    })
}

// `apply` adds the noise to a point and its intensity and advances the seed.
pub(crate) fn compact(
    scan: &[Return],
    threshold: f64,
    noise: Noise,
    seed: u32,
    apply: impl Fn(Vec3, f64, &mut u32) -> Option<(Vec3, f64)>,
) -> Option<Cloud> {
    if scan.len() > MAX_RAYS || !threshold.is_finite() || threshold < 0. || !noise.valid() {
        return None;
    }
    let mut next_seed = seed;
    let mut points = Vec::new();
    for (source, hit) in scan.iter().enumerate() {
        if !valid(hit) {
            return None;
        }
        if hit.intensity == 0. || hit.intensity < threshold {
            continue;
        }
        let (position, intensity) = apply(hit.point, hit.intensity, &mut next_seed)?;
        points.try_reserve(1).ok()?;
        points.push(Point {
            source,
            position,
            intensity,
        });
    }
    Some(Cloud { points, next_seed })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn threshold_keeps_equal_intensity_and_fills_both_echoes_on_each_axis() {
        let lidar = Lidar::new(2, 2, 1., -0.3, 0.2, 0., 20.).unwrap();
        let mut scan = [Return::default(); 8];
        scan[1] = Return {
            range: 3.,
            intensity: 0.5,
            body: Some(2),
            point: lidar.direction(0, 0).unwrap() * 3.,
        };
        let clipped = lidar.clip(&scan, 0.5, 30.).unwrap();
        assert_eq!(clipped[1], scan[1]);
        for (i, hit) in clipped.iter().enumerate() {
            if i != 1 {
                assert_eq!(hit.point, lidar.direction(i / 2 % 2, i / 4).unwrap() * 30.);
                assert_eq!(hit.body, None);
                assert_eq!(hit.intensity, 0.);
            }
        }
        let cloud = point_cloud(&clipped, 0., Noise::default(), 42).unwrap();
        assert_eq!(cloud.points.len(), 1);
        assert_eq!(cloud.points[0].source, 1);
        assert_eq!(lidar.clip(&scan, 0.6, 0.).unwrap(), [Return::default(); 8]);
        assert!(lidar.clip(&scan[..3], 0., 0.).is_none());
        assert!(lidar.clip(&scan, -1., 0.).is_none());
        assert!(lidar.clip(&scan, 0., f64::INFINITY).is_none());
    }

    #[test]
    fn csv_preserves_compact_order_and_excludes_source_indices() {
        let mut csv = Vec::new();
        let cloud = Cloud {
            next_seed: 10,
            points: vec![
                Point {
                    source: 2,
                    position: Vec3::new(3., -2., 0.5),
                    intensity: 0.75,
                },
                Point {
                    source: 7,
                    position: Vec3::Z,
                    intensity: 1.,
                },
            ],
        };
        cloud.write_csv(&mut csv).unwrap();
        assert_eq!(csv, b"3,-2,0.5,0.75\n0,0,1,1\n");
        assert!(cloud.write_csv(&mut [0u8; 2][..]).is_err());
    }
}
