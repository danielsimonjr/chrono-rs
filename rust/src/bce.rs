//! Boundary condition enforcing (BCE) markers in the shape's local frame.
//! Follows the CreatePoints methods in `src/chrono_fsi/sph/ChFsiFluidSystemSPH.cpp`,
//! including repeats at shared box edges and mirrored Cartesian equators.
//!
//! Dimensions are full lengths. Invalid sizes, spacing or layer counts and
//! requests exceeding the marker budget return `None`.

use crate::math::Vec3;
use std::f64::consts::{PI, TAU};

/// Bound one generated point cloud (and all markers of a coupling) to
/// 96 MiB. A wasm32 instance also holds about 440 bytes of step storage
/// per marker, so there the bound is 2^16 markers.
pub const MAX_MARKERS: usize = if cfg!(target_arch = "wasm32") {
    1 << 16
} else {
    1 << 22
};

fn valid(lengths: &[f64], layers: usize) -> bool {
    (1..=MAX_MARKERS).contains(&layers) && lengths.iter().all(|x| x.is_finite() && *x > 0.0)
}

fn reserve(points: &mut Vec<Vec3>, counts: &[usize]) -> Option<()> {
    let count = counts
        .iter()
        .copied()
        .try_fold(1usize, usize::checked_mul)?;
    if count > MAX_MARKERS - points.len() {
        return None;
    }
    points.try_reserve(count).ok()
}

fn divisions(length: f64, spacing: f64) -> Option<usize> {
    let count = (length / spacing).round();
    (count <= MAX_MARKERS as f64).then_some(count as usize)
}

/// XY plate centered at the origin, with subsequent layers along negative Z.
/// Clamp undersampled dimensions to one interval per half-width.
pub fn plate(x: f64, y: f64, spacing: f64, layers: usize) -> Option<Vec<Vec3>> {
    if !valid(&[x, y, spacing], layers) || !((layers - 1) as f64 * spacing).is_finite() {
        return None;
    }
    let nx = divisions(x * 0.5, spacing)?.max(1);
    let ny = divisions(y * 0.5, spacing)?.max(1);
    let mut points = Vec::new();
    reserve(&mut points, &[2 * nx + 1, 2 * ny + 1, layers])?;
    let dx = x * 0.5 / nx as f64;
    let dy = y * 0.5 / ny as f64;
    for k in 0..layers {
        for i in -(nx as i32)..=nx as i32 {
            for j in -(ny as i32)..=ny as i32 {
                points.push(Vec3::new(
                    i as f64 * dx,
                    j as f64 * dy,
                    -(k as f64) * spacing,
                ));
            }
        }
    }
    Some(points)
}

/// Selected outward walls. For each of X, Y and Z use -1 for the negative
/// face, +1 for the positive face, 2 for both or 0 for neither.
pub fn box_container(
    size: Vec3,
    faces: [i32; 3],
    spacing: f64,
    layers: usize,
) -> Option<Vec<Vec3>> {
    if !valid(&[size.x, size.y, size.z, spacing], layers)
        || !faces.iter().all(|f| (-1..=2).contains(f))
    {
        return None;
    }
    let mut points = Vec::new();
    let half = size * 0.5;
    let buffer = 2.0 * (layers - 1) as f64 * spacing;
    for (axis, x, y) in [
        (2, size.x, size.y),
        (0, size.z + buffer, size.y),
        (1, size.x + buffer, size.z + buffer),
    ] {
        if faces[axis] == 0 {
            continue;
        }
        let wall = plate(x, y, spacing, layers)?;
        for side in [-1, 1] {
            if faces[axis] != 2 && faces[axis] != side {
                continue;
            }
            reserve(&mut points, &[wall.len()])?;
            let sign = side as f64;
            for p in &wall {
                // Exact quarter turns avoid residual components at shared edges.
                let marker = match axis {
                    0 => Vec3::new(sign * (half.x - p.z), p.y, sign * p.x),
                    1 => Vec3::new(p.x, sign * (half.y - p.z), sign * p.y),
                    _ => Vec3::new(p.x, -sign * p.y, sign * (half.z - p.z)),
                };
                if !marker.is_finite() {
                    return None;
                }
                points.push(marker);
            }
        }
    }
    Some(points)
}

/// Centered box with layers extending inward or outward from the surface.
/// Thin solids are filled on a Cartesian lattice.
pub fn box_shell(size: Vec3, spacing: f64, layers: usize, exterior: bool) -> Option<Vec<Vec3>> {
    if !valid(&[size.x, size.y, size.z, spacing], layers) {
        return None;
    }
    let mut n = [0; 3];
    let mut delta = [0.0; 3];
    let lengths = [size.x, size.y, size.z];
    for i in 0..3 {
        let count = divisions(lengths[i], spacing)?.max(usize::from(exterior));
        n[i] = count + 1;
        if count > 0 {
            delta[i] = lengths[i] / count as f64;
        }
    }
    let mut points = Vec::new();
    if !exterior && n.iter().any(|&count| count <= 2 * layers) {
        reserve(&mut points, &n)?;
        for i in 0..n[0] {
            for j in 0..n[1] {
                for k in 0..n[2] {
                    points.push(
                        Vec3::new(
                            i as f64 * delta[0],
                            j as f64 * delta[1],
                            k as f64 * delta[2],
                        ) - size * 0.5,
                    );
                }
            }
        }
        return Some(points);
    }

    let pad = if exterior { layers - 1 } else { 0 };
    let extent = n.map(|v| v + 2 * pad);
    let half = std::array::from_fn::<_, 3, _>(|i| lengths[i] * 0.5 + pad as f64 * delta[i]);
    if half.iter().any(|x| !x.is_finite()) {
        return None;
    }
    for layer in 0..layers {
        for axis in 0..3 {
            let u = (axis + 1) % 3;
            let v = (axis + 2) % 3;
            // Earlier axes use their original span, later axes the inflated span.
            let span = |i: usize| {
                if i < axis {
                    pad..pad + n[i]
                } else {
                    0..extent[i]
                }
            };
            reserve(&mut points, &[2, span(u).len(), span(v).len()])?;
            let mut p = [0.0; 3];
            for i in span(u) {
                p[u] = i as f64 * delta[u] - half[u];
                for j in span(v) {
                    p[v] = j as f64 * delta[v] - half[v];
                    if !p[u].is_finite() || !p[v].is_finite() {
                        return None;
                    }
                    for sign in [-1.0, 1.0] {
                        p[axis] = sign * (half[axis] - layer as f64 * delta[axis]);
                        points.push(Vec3::new(p[0], p[1], p[2]));
                    }
                }
            }
        }
    }
    Some(points)
}

/// Spherical boundary layers on polar rings or a reflected Cartesian grid.
pub fn sphere(
    radius: f64,
    spacing: f64,
    layers: usize,
    exterior: bool,
    polar: bool,
) -> Option<Vec<Vec3>> {
    if !valid(&[radius, spacing], layers) {
        return None;
    }
    let n = divisions(radius, spacing)?;
    let mut points = Vec::new();
    if polar {
        let fill = !exterior && n < layers;
        let (start, step, count) = if exterior {
            (radius, spacing, layers)
        } else if fill {
            (0.0, radius / n.max(1) as f64, n + 1)
        } else {
            (radius - (layers - 1) as f64 * spacing, spacing, layers)
        };
        // Interior rings retain at least one sample at the pole.
        let samples = |length| -> Option<usize> {
            let count = divisions(length, spacing)?;
            Some(if exterior {
                count
            } else {
                count.saturating_sub(1).max(1)
            })
        };
        for layer in 0..count {
            let r = start + layer as f64 * step;
            let rings = samples(PI * r)?;
            for i in 0..rings {
                let phi = i as f64 * (PI / rings as f64);
                let width = r * phi.sin();
                let z = r * phi.cos();
                let num = samples(TAU * width)?;
                reserve(&mut points, &[num])?;
                for j in 0..num {
                    let theta = j as f64 * (TAU / num as f64);
                    points.push(Vec3::new(width * theta.cos(), width * theta.sin(), z));
                }
            }
        }
        return Some(points);
    }

    let n = n.max(1);
    let delta = radius / n as f64;
    let extra = if exterior { layers } else { 0 };
    let outer = radius + extra as f64 * delta;
    let n = n + extra;
    if !(outer * outer).is_normal() {
        return None;
    }
    for k in 0..=n {
        let z = k as f64 * delta;
        let r2 = (outer * outer - z * z).max(0.0);
        let r = r2.sqrt();
        let inner = if k + layers >= n {
            0.0
        } else {
            (r - layers as f64 * delta).max(0.0)
        };
        let max_sq = if exterior { r2 } else { r * r };
        let bound = if exterior { n } else { divisions(r, spacing)? } as i32;
        for i in -bound..=bound {
            let x = i as f64 * delta;
            if x * x > max_sq {
                continue;
            }
            // Clip the row to the annulus to avoid scanning empty volume.
            let hi = bound.min(((max_sq - x * x).sqrt() / delta).ceil() as i32);
            let lo = ((inner * inner - x * x).max(0.0).sqrt() / delta).floor() as i32;
            for j in (-hi..=-lo).chain(lo.max(1)..=hi) {
                let y = j as f64 * delta;
                let d2 = x * x + y * y;
                if d2 >= inner * inner && d2 <= max_sq {
                    reserve(&mut points, &[2])?;
                    points.push(Vec3::new(x, y, z));
                    points.push(Vec3::new(x, y, -z));
                }
            }
        }
    }
    Some(points)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIZE: Vec3 = Vec3::new(2.0, 2.0, 2.0);

    #[test]
    fn plate_and_selected_walls() {
        let plate = plate(2.0, 4.0, 1.0, 2).unwrap();
        assert_eq!(plate.len(), 30);
        assert_eq!(plate[0], Vec3::new(-1.0, -2.0, 0.0));
        assert_eq!(plate[29], Vec3::new(1.0, 2.0, -1.0));
        let walls = box_container(SIZE, [1, 0, -1], 1.0, 2).unwrap();
        assert_eq!(walls.len(), 18 + 30);
        assert!(walls[..18].iter().all(|p| p.z <= -1.0));
        assert!(walls[18..].iter().all(|p| p.x >= 1.0));
        assert_eq!(walls[18], Vec3::new(1.0, -1.0, -2.0));
        let both = box_container(SIZE, [0, 2, 0], 1.0, 2).unwrap();
        assert_eq!(both.len(), 100);
        assert!(both.iter().all(|p| p.y.abs() >= 1.0));
    }

    #[test]
    fn filled_box_and_shared_face_samples() {
        let thin = box_shell(SIZE, 1.0, 2, false).unwrap();
        assert_eq!(thin.len(), 27);
        assert!(thin.contains(&Vec3::ZERO));
        let shell = box_shell(SIZE, 1.0, 1, false).unwrap();
        assert_eq!(shell.len(), 54);
        assert!(!shell.contains(&Vec3::ZERO));
        assert_eq!(shell.iter().filter(|&&p| p == SIZE * 0.5).count(), 3);
        let outside = box_shell(SIZE, 1.0, 2, true).unwrap();
        assert_eq!(outside.len(), 196);
        assert!(outside.contains(&SIZE));
        assert!(outside
            .iter()
            .all(|p| p.x.abs().max(p.y.abs()).max(p.z.abs()) >= 1.0));
    }

    #[test]
    fn polar_and_cartesian_shells() {
        let polar = sphere(1.0, 1.0, 1, false, true).unwrap();
        assert_eq!(polar.len(), 6);
        assert_eq!(polar[0], Vec3::Z);
        assert!(polar.iter().all(|p| (p.norm() - 1.0).abs() < 1e-12));
        let grid = sphere(1.0, 1.0, 1, false, false).unwrap();
        assert_eq!(grid.len(), 12);
        assert_eq!(grid.iter().filter(|&&p| p == Vec3::X).count(), 2);
        let rings = sphere(1.0, 1.0, 2, true, true).unwrap();
        for radius in [1.0, 2.0] {
            assert!(rings.iter().any(|p| (p.norm() - radius).abs() < 1e-12));
        }
        assert!(rings.iter().all(|p| {
            let r = p.norm();
            (r - 1.0).abs() < 1e-12 || (r - 2.0).abs() < 1e-12
        }));

        // With unit spacing the grid coordinates are integers. Their squared
        // lengths are exact, while nested hypot can round the radius up.
        let outer = sphere(1.0, 1.0, 2, true, false).unwrap();
        assert!(outer.contains(&Vec3::new(1., 2., 2.)));
        assert!(outer.iter().all(|p| p.norm_squared() <= 9.0));
    }

    #[test]
    fn invalid_and_oversize_requests_fail() {
        assert!(plate(1e15, 2.0, 1.0, 1).is_none());
        assert!(plate(10000.0, 10000.0, 1.0, 1).is_none());
        assert!(sphere(1.0, f64::NAN, 2, false, true).is_none());
        assert!(box_shell(SIZE, 1.0, 0, false).is_none());
        assert!(box_container(SIZE, [0, -2, 0], 1.0, 1).is_none());
    }
}
