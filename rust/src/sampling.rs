// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Particle distributions from `src/chrono/utils/ChUtilsSamplers.h`.
//! All dimensions are measured from the center. A zero half-height gives
//! a disk or rectangle. Invalid geometry or spacing returns None.

use crate::math::Vec3;
use std::{collections::HashMap, f64::consts::TAU};

#[derive(Debug, Clone, Copy)]
pub enum Axis {
    X,
    Y,
    Z,
}

#[derive(Debug, Clone, Copy)]
pub enum Volume {
    /// Box half dimensions.
    Box(Vec3),
    /// Sphere radius.
    Sphere(f64),
    Cylinder {
        axis: Axis,
        radius: f64,
        half_height: f64,
    },
}

impl Volume {
    fn bounds(self, center: Vec3) -> Option<Vec3> {
        let s = match self {
            Self::Box(s) => s,
            Self::Sphere(r) => Vec3::new(r, r, r),
            Self::Cylinder {
                axis,
                radius: r,
                half_height: h,
            } => match axis {
                Axis::X => Vec3::new(h, r, r),
                Axis::Y => Vec3::new(r, h, r),
                Axis::Z => Vec3::new(r, r, h),
            },
        };
        (s.x >= 0.0
            && s.y >= 0.0
            && s.z >= 0.0
            && (s * 2.0).is_finite()
            && (center + s).is_finite()
            && (center - s).is_finite())
        .then_some(s)
    }

    fn contains(self, d: Vec3, half: Vec3) -> bool {
        let fuzz = 1e-6 * half.x.min(1.0);
        match self {
            Self::Box(_) => {
                d.x.abs() <= half.x + fuzz
                    && d.y.abs() <= half.y + fuzz
                    && d.z.abs() <= half.z + fuzz
            }
            // ChSampler::accept: the length of the offset as sqrt(x² + y² + z²), and the
            // squared radial distance against the squared fuzzed radius, in the C++ order.
            Self::Sphere(r) => (d.x * d.x + d.y * d.y + d.z * d.z).sqrt() <= r + fuzz,
            Self::Cylinder {
                axis,
                radius,
                half_height,
            } => {
                let (height, radial2) = match axis {
                    Axis::X => (d.x, d.y * d.y + d.z * d.z),
                    Axis::Y => (d.y, d.z * d.z + d.x * d.x),
                    Axis::Z => (d.z, d.x * d.x + d.y * d.y),
                };
                let r = radius + fuzz;
                radial2 <= r * r && height.abs() <= half_height + fuzz
            }
        }
    }
}

// Reject impossible output sizes before entering any nested loops.
fn capacity([nx, ny, nz]: [usize; 3]) -> Option<usize> {
    let n = nx.checked_mul(ny)?.checked_mul(nz)?;
    // Keep one cloud at 24 MiB in a 32-bit WebAssembly instance, the bound
    // of the sampler exports (2^20 lattice sites).
    #[cfg(target_arch = "wasm32")]
    if n > 1 << 20 {
        return None;
    }
    (n <= isize::MAX as usize / size_of::<Vec3>()).then_some(n)
}

/// ChGridSampler adjusts spacing on each axis to reach both faces, or
/// centers a single layer when the extent is less than half a spacing.
pub fn grid(center: Vec3, volume: Volume, spacing: Vec3) -> Option<Vec<Vec3>> {
    let half = volume.bounds(center)?;
    if !spacing.is_finite() || spacing.x <= 0. || spacing.y <= 0. || spacing.z <= 0. {
        return None;
    }
    let axis = |c: f64, h: f64, step: f64| {
        let n = (2.0 * h / step).round();
        if n == 0.0 {
            (1, c, 0.0)
        } else {
            ((n as usize).saturating_add(1), c - h, 2.0 * h / n)
        }
    };
    let (nx, x, dx) = axis(center.x, half.x, spacing.x);
    let (ny, y, dy) = axis(center.y, half.y, spacing.y);
    let (nz, z, dz) = axis(center.z, half.z, spacing.z);
    let mut out = Vec::new();
    out.try_reserve_exact(capacity([nx, ny, nz])?).ok()?;
    for i in 0..nx {
        for j in 0..ny {
            for k in 0..nz {
                let p = Vec3::new(x + i as f64 * dx, y + j as f64 * dy, z + k as f64 * dz);
                if volume.contains(p - center, half) {
                    out.push(p);
                }
            }
        }
    }
    Some(out)
}

/// ChHCPSampler stacks staggered triangular lattices starting at the low corner.
pub fn hcp(center: Vec3, volume: Volume, spacing: f64) -> Option<Vec<Vec3>> {
    let half = volume.bounds(center)?;
    if !spacing.is_finite() || spacing <= 0.0 {
        return None;
    }
    let corner = center - half;
    let dx = spacing;
    let dy = spacing * (3.0_f64.sqrt() / 2.0);
    let dz = spacing * (2.0_f64 / 3.0).sqrt();
    let count = |h: f64, d: f64| ((2.0 * h / d) as usize).saturating_add(1);
    let [nx, ny, nz] = [count(half.x, dx), count(half.y, dy), count(half.z, dz)];
    let mut out = Vec::new();
    out.try_reserve_exact(capacity([nx, ny, nz])?).ok()?;
    for k in 0..nz {
        let offset_y = (k % 2) as f64 * dy / 3.0;
        for j in 0..ny {
            let offset_x = ((j + k) % 2) as f64 * dx / 2.0;
            for i in 0..nx {
                let p = corner
                    + Vec3::new(
                        offset_x + i as f64 * dx,
                        offset_y + j as f64 * dy,
                        k as f64 * dz,
                    );
                if volume.contains(p - center, half) {
                    out.push(p);
                }
            }
        }
    }
    Some(out)
}

/// SplitMix64 gives a local reproducible stream, including for seed zero.
/// The samplers and the particle emitter share this one definition.
#[derive(Clone, Debug)]
pub(crate) struct SplitMix64(pub(crate) u64);
impl SplitMix64 {
    /// Uniform double in `[0, 1)`.
    pub(crate) fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1_u64 << 53) as f64
    }

    fn offset(&mut self, plane: Option<Axis>, spacing: f64) -> Vec3 {
        let r = spacing * (1.0 + self.unit());
        let (s, c) = (TAU * self.unit()).sin_cos();
        let direction = match plane {
            Some(Axis::Z) => Vec3::new(c, s, 0.0),
            Some(Axis::Y) => Vec3::new(c, 0.0, s),
            Some(Axis::X) => Vec3::new(0.0, c, s),
            None => {
                let (sin, cos) = (TAU * self.unit()).sin_cos();
                Vec3::new(c * sin, s * sin, cos)
            }
        };
        direction * r
    }
}

/// Bridson Poisson disk sampling with 30 attempts per active point.
/// As in ChPDSampler the first thin axis (z, y, x) whose half dimension
/// is below spacing is sampled through the center. Seeded point sequences
/// use a local generator and need not match a specific C++ standard library.
pub fn poisson(center: Vec3, volume: Volume, spacing: f64, seed: u64) -> Option<Vec<Vec3>> {
    let half = volume.bounds(center)?;
    if !spacing.is_finite() || spacing <= 0.0 {
        return None;
    }
    let mut extent = half;
    let plane = if half.z < spacing {
        extent.z = 0.0;
        Some(Axis::Z)
    } else if half.y < spacing {
        extent.y = 0.0;
        Some(Axis::Y)
    } else if half.x < spacing {
        extent.x = 0.0;
        Some(Axis::X)
    } else {
        None
    };
    let cell = spacing
        / if plane.is_some() {
            2.0_f64.sqrt()
        } else {
            3.0_f64.sqrt()
        };
    let count = |h: f64| ((2.0 * h / cell) as usize).saturating_add(1);
    capacity([count(extent.x), count(extent.y), count(extent.z)])?;
    let key = |p: Vec3| {
        let q = (p - center) / cell;
        [q.x.floor() as i64, q.y.floor() as i64, q.z.floor() as i64]
    };

    let mut rng = SplitMix64(seed);
    let first = loop {
        let p = center
            + Vec3::new(
                (2.0 * rng.unit() - 1.0) * extent.x,
                (2.0 * rng.unit() - 1.0) * extent.y,
                (2.0 * rng.unit() - 1.0) * extent.z,
            );
        if volume.contains(p - center, half) {
            break p;
        }
    };
    let mut cells = HashMap::from([(key(first), first)]);
    let mut active = vec![first];
    let mut points = vec![first];
    while !active.is_empty() {
        let index = (rng.unit() * active.len() as f64) as usize;
        let before = points.len();
        'attempt: for _ in 0..30 {
            let p = active[index] + rng.offset(plane, spacing);
            if !volume.contains(p - center, half) {
                continue;
            }
            let [x, y, z] = key(p);
            // The diagonal of one cell equals spacing. Check only cells
            // within two indices on each axis, as in ChPDGrid.
            for i in x - 2..=x + 2 {
                for j in y - 2..=y + 2 {
                    for k in z - 2..=z + 2 {
                        if let Some(&other) = cells.get(&[i, j, k]) {
                            if [i, j, k] == [x, y, z] || (p - other).norm() < spacing {
                                continue 'attempt;
                            }
                        }
                    }
                }
            }
            cells.insert([x, y, z], p);
            points.push(p);
            active.push(p);
        }
        if points.len() == before {
            active.swap_remove(index);
        }
    }
    Some(points)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grid_adjusts_to_faces_and_centers_thin_axes() {
        let points = grid(
            Vec3::Z,
            Volume::Box(Vec3::new(1., 1., 0.1)),
            Vec3::new(0.7, 1., 0.5),
        )
        .unwrap();
        assert_eq!(points.len(), 12);
        assert_eq!(points[0], Vec3::new(-1., -1., 1.));
        assert_eq!(points[11], Vec3::new(1., 1., 1.));
        assert!((points[3].x + 1.0 / 3.0).abs() < 1e-14);
        assert!(points.iter().all(|p| p.z == 1.));
    }

    #[test]
    fn grid_clips_spheres_and_disks() {
        let step = Vec3::new(1., 1., 1.);
        assert_eq!(grid(Vec3::ZERO, Volume::Sphere(1.), step).unwrap().len(), 7);
        for axis in [Axis::X, Axis::Y, Axis::Z] {
            let volume = Volume::Cylinder {
                axis,
                radius: 1.,
                half_height: 0.,
            };
            assert_eq!(grid(Vec3::X, volume, step).unwrap().len(), 5);
        }
    }

    fn check_spacing(points: &[Vec3], spacing: f64) {
        for (i, &p) in points.iter().enumerate() {
            for &q in &points[..i] {
                assert!((p - q).norm() >= spacing - 1e-13);
            }
        }
    }

    #[test]
    fn hcp_staggered_rows_and_layers() {
        let center = Vec3::new(1., 1., 1.);
        let points = hcp(center, Volume::Box(center), 1.).unwrap();
        assert_eq!(points[0], Vec3::ZERO);
        assert_eq!(points[3], Vec3::new(0.5, 3_f64.sqrt() / 2., 0.));
        assert_eq!(
            points[8],
            Vec3::new(0.5, 3_f64.sqrt() / 6., (2_f64 / 3.).sqrt())
        );
        check_spacing(&points, 1.);
    }

    #[test]
    fn poisson_repeatable_and_separated_in_volume_and_plane() {
        let center = Vec3::Y;
        let sphere = Volume::Sphere(1.);
        let points = poisson(center, sphere, 0.5, 0).unwrap();
        assert!(points.len() > 10);
        assert!(points.iter().all(|p| (*p - center).norm() <= 1.000001));
        assert_eq!(points, poisson(center, sphere, 0.5, 0).unwrap());
        check_spacing(&points, 0.5);
        let disk = Volume::Cylinder {
            axis: Axis::Y,
            radius: 2.,
            half_height: 0.,
        };
        let points = poisson(center, disk, 0.5, 42).unwrap();
        assert!(points.len() > 12);
        assert!(points
            .iter()
            .all(|p| p.y == 1. && crate::math::hypot(p.x, p.z) <= 2.000001));
        check_spacing(&points, 0.5);
    }

    #[test]
    fn invalid_inputs_are_rejected_before_enumeration() {
        assert!(grid(Vec3::ZERO, Volume::Sphere(-1.), Vec3::new(1., 1., 1.)).is_none());
        assert!(grid(Vec3::ZERO, Volume::Sphere(1.), Vec3::new(1., 0., 1.)).is_none());
        assert!(hcp(Vec3::ZERO, Volume::Sphere(1.), f64::NAN).is_none());
        assert!(poisson(Vec3::ZERO, Volume::Sphere(1.), 1e-30, 0).is_none());
    }
}
